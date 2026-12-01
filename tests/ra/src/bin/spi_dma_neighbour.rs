#![no_std]
#![no_main]

//! SPI0 DMA with the M85 D-cache on: a receive buffer that shares its first and last cache lines
//! with variables the CPU writes during the transfer keeps both the received data and those
//! writes; and the 0 word sent for reads is 0 on the bus even when SRAM held something else under
//! a cached 0.

use core::ptr::{addr_of, addr_of_mut, read_volatile, write_volatile};

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::dma::{self, Dma};
use embassy_ra::rcc;
use embassy_ra::spi::{self, Config, Spi};
use embassy_ra::time::Hertz;
use embassy_time::Timer;
use panic_probe as _;

embassy_ra::bind_interrupts!(struct TxIrq {
    IEL8 => dma::InterruptHandler;
});
embassy_ra::bind_interrupts!(struct RxIrq {
    IEL9 => dma::InterruptHandler;
});

/// `buf` starts 4 bytes into a line (after `head`) and ends 4 bytes before `tail`'s line ends.
#[repr(C, align(32))]
struct Shared {
    head: u32,
    buf: [u8; 1000],
    tail: u32,
}
static mut SHARED: Shared = Shared {
    head: 0,
    buf: [0; 1000],
    tail: 0,
};

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut config = Config::default();
    config.frequency = Hertz::mhz(1);
    let mut spi = Spi::new(
        p.SPI0_B,
        p.P610,
        p.P611,
        p.P609,
        Dma::new(p.DMAC00, TxIrq),
        Dma::new(p.DMAC01, RxIrq),
        config,
    );
    spi.__test_loopback(true);
    let mut cp = unsafe { cortex_m::Peripherals::steal() };
    cp.SCB.enable_dcache(&mut cp.CPUID);

    let tx: [u8; 1000] = core::array::from_fn(|i| (i * 11 + 3) as u8);
    // Safety: SHARED's fields are only touched here, the DMA writing `buf` only during the transfer.
    let s = unsafe { &mut *addr_of_mut!(SHARED) };
    let (head, tail) = (addr_of_mut!(s.head), addr_of_mut!(s.tail));
    let buf = unsafe { &mut *addr_of_mut!(s.buf) };
    // 1000 bytes at 1 MHz take 8 ms; the writes land in the middle.
    let writer = async {
        Timer::after_millis(2).await;
        unsafe {
            write_volatile(head, 0x1234_5678);
            write_volatile(tail, 0x9ABC_DEF0);
        }
    };
    let (r, ()) = embassy_futures::join::join(spi.transfer(buf, &tx), writer).await;
    r.unwrap();
    // Safety: as above.
    let (h, t) = unsafe { (read_volatile(addr_of!(s.head)), read_volatile(addr_of!(s.tail))) };
    defmt::assert_eq!(h, 0x1234_5678, "write to the head line's neighbour lost");
    defmt::assert_eq!(t, 0x9ABC_DEF0, "write to the tail line's neighbour lost");
    defmt::assert!(s.buf == tx, "received data differs");

    // A cached 0 over 0xFF in SRAM: what the SPI sends for reads must still be 0.
    spi::__test_scratch_stale();
    let mut rx = [0xEEu8; 64];
    spi.read(&mut rx).await.unwrap();
    defmt::assert_eq!(rx, [0u8; 64], "reads sent the stale fill word");
    cp.SCB.disable_dcache(&mut cp.CPUID);
    embassy_ra_tests::pass()
}

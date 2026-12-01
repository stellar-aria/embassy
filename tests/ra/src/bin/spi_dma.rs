#![no_std]
#![no_main]

//! SPI0 async DMA transfers in loopback: 4096 bytes at 31.25 MHz (received = sent, close to the bit
//! rate), 32-bit words, write then read, unequal lengths, longer than one DMA count, in place,
//! embedded-hal-async, and the
//! same with the M85 D-cache on and buffers that share cache lines with other data.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::dma::{self, Dma};
use embassy_ra::rcc;
use embassy_ra::spi::{Config, Spi};
use embassy_ra::time::Hertz;
use panic_probe as _;

embassy_ra::bind_interrupts!(struct TxIrq {
    IEL8 => dma::InterruptHandler;
});
embassy_ra::bind_interrupts!(struct RxIrq {
    IEL9 => dma::InterruptHandler;
});

#[repr(C, align(32))]
struct Bufs {
    tx: [u8; 4100],
    rx: [u8; 4100],
}
static mut BUFS: Bufs = Bufs {
    tx: [0; 4100],
    rx: [0; 4100],
};
static mut BIG_TX: [u8; 70_000] = [0; 70_000];
static mut BIG_RX: [u8; 70_000] = [0; 70_000];

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();
    let mut config = Config::default();
    config.frequency = Hertz(31_250_000);
    let tx_dma = Dma::new(p.DMAC00, TxIrq);
    let rx_dma = Dma::new(p.DMAC01, RxIrq);
    let mut spi = Spi::new(p.SPI0_B, p.P610, p.P611, p.P609, tx_dma, rx_dma, config);
    spi.__test_loopback(true);
    // Safety: the only user of BUFS.
    let b = unsafe { &mut *core::ptr::addr_of_mut!(BUFS) };
    for (i, x) in b.tx.iter_mut().enumerate() {
        *x = (i * 7 + i / 253) as u8;
    }

    let c0 = embassy_ra_tests::cycles();
    spi.transfer(&mut b.rx[..4096], &b.tx[..4096]).await.unwrap();
    let ns = embassy_ra_tests::cycles().wrapping_sub(c0);
    defmt::info!("4096 bytes at 31.25 MHz: {=u32} ns", ns);
    defmt::assert!(b.rx[..4096] == b.tx[..4096], "4096-byte transfer differs");
    defmt::assert!(ns <= 4096 * 8 * 32 * 12 / 10, "{} ns", ns);

    let wtx: [u32; 1024] = core::array::from_fn(|i| (i as u32).wrapping_mul(0x9E37_79B9) ^ 0x8000_0001);
    let mut wrx = [0u32; 1024];
    spi.transfer(&mut wrx, &wtx).await.unwrap();
    defmt::assert_eq!(wtx, wrx);

    spi.write(&b.tx[..1000]).await.unwrap();
    b.rx[..1000].fill(0xEE);
    spi.read(&mut b.rx[..1000]).await.unwrap();
    defmt::assert!(b.rx[..1000].iter().all(|x| *x == 0), "read of 0x00 writes");

    // Unequal lengths, as embedded-hal says.
    let mut rx = [0xEEu8; 10];
    spi.transfer(&mut rx, &b.tx[..4]).await.unwrap();
    defmt::assert_eq!(rx[..4], b.tx[..4]);
    defmt::assert_eq!(rx[4..], [0u8; 6]);
    let mut rx = [0u8; 4];
    spi.transfer(&mut rx, &b.tx[..10]).await.unwrap();
    defmt::assert_eq!(rx, b.tx[..4]);
    let mut rx = [0u8; 1];
    spi.transfer(&mut rx, &[0x3C]).await.unwrap();
    defmt::assert_eq!(rx, [0x3C]);

    let mut buf: [u16; 64] = core::array::from_fn(|i| 0xF00D ^ i as u16);
    let want = buf;
    spi.transfer_in_place(&mut buf).await.unwrap();
    defmt::assert_eq!(buf, want);

    // Longer than one DMA count (65 535): two segments; then three (3 written, 70 000 read).
    // Safety: the only users of these statics.
    let (btx, brx) = unsafe {
        (
            &mut *core::ptr::addr_of_mut!(BIG_TX),
            &mut *core::ptr::addr_of_mut!(BIG_RX),
        )
    };
    for (i, x) in btx.iter_mut().enumerate() {
        *x = (i ^ (i >> 8)) as u8;
    }
    spi.transfer(&mut brx[..], &btx[..]).await.unwrap();
    defmt::assert!(brx[..] == btx[..], "70 000-byte transfer differs");
    brx.fill(0xEE);
    spi.transfer(&mut brx[..], &btx[..3]).await.unwrap();
    defmt::assert_eq!(brx[..3], btx[..3]);
    defmt::assert!(brx[3..].iter().all(|x| *x == 0), "reads past a 3-byte write");

    use embedded_hal_async::spi::SpiBus;
    let mut rx = [0u8; 5];
    SpiBus::transfer(&mut spi, &mut rx, &b.tx[..5]).await.unwrap();
    defmt::assert_eq!(rx, b.tx[..5]);

    // D-cache on: buffers starting and ending mid-line, CPU-written data not yet in SRAM.
    let mut cp = unsafe { cortex_m::Peripherals::steal() };
    cp.SCB.enable_dcache(&mut cp.CPUID);
    for (i, x) in b.tx.iter_mut().enumerate() {
        *x = (i * 3 + 1) as u8;
    }
    b.rx.fill(0x77);
    spi.transfer(&mut b.rx[3..3003], &b.tx[5..3005]).await.unwrap();
    defmt::assert!(b.rx[3..3003] == b.tx[5..3005], "transfer with the D-cache on differs");
    defmt::assert!(
        b.rx[..3].iter().chain(&b.rx[3003..]).all(|x| *x == 0x77),
        "neighbours changed"
    );
    let mut buf: [u8; 77] = core::array::from_fn(|i| i as u8 ^ 0x5A);
    let want = buf;
    spi.transfer_in_place(&mut buf[..]).await.unwrap();
    defmt::assert_eq!(buf, want);
    cp.SCB.disable_dcache(&mut cp.CPUID);
    embassy_ra_tests::pass()
}

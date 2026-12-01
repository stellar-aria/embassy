#![no_std]
#![no_main]

//! A safe memcpy with the D-cache on must not lose CPU writes to bytes that share cache lines with
//! its destination but aren't part of it (here: the other halves of split_at_mut), written while
//! the DMA runs.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_ra::dma::{self, Dma};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use embassy_time::Timer;
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL8 => dma::InterruptHandler;
});

const N: usize = 65_536;

#[repr(C, align(32))]
struct Buf([u8; N + 64]);

static mut SRC: [u8; N] = [0; N];
static mut BUF: Buf = Buf([0; N + 64]);

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut cp = unsafe { cortex_m::Peripherals::steal() };
    cp.SCB.enable_icache();
    cp.SCB.enable_dcache(&mut cp.CPUID);
    let mut dma = Dma::new(p.DMAC00, Irqs);
    let src = unsafe { &mut *core::ptr::addr_of_mut!(SRC) };
    for (i, b) in src.iter_mut().enumerate() {
        *b = (i as u8) ^ 0x3C;
    }
    let buf = unsafe { &mut (*core::ptr::addr_of_mut!(BUF)).0 };
    buf.fill(0xA5);
    // dst starts 8 bytes into a cache line and ends 56 bytes before the end of one.
    let (head, rest) = buf.split_at_mut(8);
    let (dst, tail) = rest.split_at_mut(N);

    join(dma.memcpy(&src[..], dst), async {
        Timer::after_micros(200).await;
        head[0] = 0x55;
        tail[0] = 0x66;
    })
    .await;

    defmt::assert!(dst[..] == src[..], "the copy differs");
    defmt::assert_eq!(head[0], 0x55, "a write before the destination was lost");
    defmt::assert_eq!(tail[0], 0x66, "a write after the destination was lost");
    defmt::assert!(head[1..].iter().all(|&b| b == 0xA5) && tail[1..].iter().all(|&b| b == 0xA5));
    embassy_ra_tests::pass()
}

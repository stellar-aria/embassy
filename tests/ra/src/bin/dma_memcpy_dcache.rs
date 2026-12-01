#![no_std]
#![no_main]

//! DMA with the M85 D-cache on: the copy sees what the CPU just wrote, the CPU sees what the DMA
//! wrote, and bytes sharing cache lines with an unaligned destination survive.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::dma::{self, Dma};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL8 => dma::InterruptHandler;
});

#[repr(C, align(32))]
struct Lines([u8; 256]);

static mut SRC: Lines = Lines([0; 256]);
static mut DST: Lines = Lines([0; 256]);

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut cp = unsafe { cortex_m::Peripherals::steal() };
    cp.SCB.enable_icache();
    cp.SCB.enable_dcache(&mut cp.CPUID);
    let mut dma = Dma::new(p.DMAC00, Irqs);
    let (src, dst) = unsafe {
        (
            &mut (*core::ptr::addr_of_mut!(SRC)).0,
            &mut (*core::ptr::addr_of_mut!(DST)).0,
        )
    };

    for round in 0..4u8 {
        // Written just now: in the D-cache, not yet in SRAM.
        for (i, b) in src.iter_mut().enumerate() {
            *b = (i as u8).wrapping_mul(3).wrapping_add(round);
        }
        dst.fill(0xA5);
        // Read the destination so its lines are in the cache too.
        let _ = core::hint::black_box(dst[7] as u32 + dst[106] as u32);

        dma.memcpy(&src[..100], &mut dst[7..107]).await;

        defmt::assert!(dst[7..107] == src[..100], "round {=u8}: the copy is stale", round);
        defmt::assert!(
            dst[..7].iter().all(|&b| b == 0xA5),
            "round {=u8}: bytes before were lost",
            round
        );
        defmt::assert!(
            dst[107..].iter().all(|&b| b == 0xA5),
            "round {=u8}: bytes after were lost",
            round
        );
    }
    embassy_ra_tests::pass()
}

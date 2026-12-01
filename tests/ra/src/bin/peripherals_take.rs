#![no_std]
#![no_main]

//! The HAL must not take cortex-m's core peripherals from the application: after init (which
//! touches the caches) and a DMA copy with the D-cache on, `cortex_m::Peripherals::take()` works.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::dma::{self, Dma};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL8 => dma::InterruptHandler;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    // Turn the D-cache on behind cortex-m's back, through SCB.CCR, so the HAL's cache paths run.
    unsafe {
        (*cortex_m::peripheral::SCB::PTR).ccr.modify(|r| r | (1 << 16));
    }
    let mut dma = Dma::new(p.DMAC00, Irqs);
    let a = [7u8; 300];
    let mut b = [0u8; 300];
    dma.memcpy(&a, &mut b).await;
    defmt::assert!(a == b);
    defmt::assert!(
        cortex_m::Peripherals::take().is_some(),
        "the HAL took cortex-m's peripherals"
    );
    embassy_ra_tests::pass()
}

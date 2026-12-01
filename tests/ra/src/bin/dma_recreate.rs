#![no_std]
#![no_main]

//! A dropped `Dma` gives back its channel, slot and event: the same channel can be taken again.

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
    let mut p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    for round in 0..3u32 {
        let mut dma = Dma::new(p.DMAC00.reborrow(), Irqs);
        let a = [round; 16];
        let mut b = [u32::MAX; 16];
        dma.memcpy(&a, &mut b).await;
        defmt::assert_eq!(a, b);
        drop(dma);
    }
    embassy_ra_tests::pass()
}

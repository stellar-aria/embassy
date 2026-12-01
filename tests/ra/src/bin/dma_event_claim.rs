#![no_std]
#![no_main]

//! A running event-paced transfer owns its trigger event: binding the event elsewhere (another
//! channel's trigger, or an IEL slot) is refused while it runs, and allowed after it ends.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_ra::claim::{Resource, try_claim};
use embassy_ra::dma::{self, Dma};
use embassy_ra::icu::Event;
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use embassy_time::Timer;
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL8 => dma::InterruptHandler;
});

/// GPT323 never runs, so its overflow never fires.
const GPT3_OVF: Event = Event(0x1A2);

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut dma = Dma::new(p.DMAC00, Irqs);
    let mut buf = [0u32; 4];
    let src = pac::GPT323.gtcnt().as_ptr() as *const u32;

    let during = match select(unsafe { dma.read(GPT3_OVF, src, &mut buf) }, async {
        Timer::after_micros(100).await;
        try_claim(Resource::Event(0x1A2))
    })
    .await
    {
        Either::First(_) => defmt::panic!("the read completed without its event"),
        Either::Second(r) => r,
    };
    defmt::assert!(
        during.is_err(),
        "the trigger event could be claimed while the transfer ran"
    );

    defmt::assert!(
        try_claim(Resource::Event(0x1A2)).is_ok(),
        "the trigger event stayed claimed after the transfer"
    );
    embassy_ra_tests::pass()
}

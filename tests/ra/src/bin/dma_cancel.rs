#![no_std]
#![no_main]

//! A transfer future dropped before it completes stops the channel and unhooks its trigger; the
//! channel works afterwards.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::dma::{self, Dma};
use embassy_ra::icu::Event;
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use embassy_time::{Duration, with_timeout};
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL8 => dma::InterruptHandler;
});

/// GPT3_OVF (Table 14.5): GPT323 is never started, so the event never fires.
const GPT3_OVF: Event = Event(0x1A2);
/// This core's ICU DELSR0 (User's Manual 14.2, ICU + 0x280).
const DELSR0: *const u32 = 0x4000_C280 as *const u32;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut dma = Dma::new(p.DMAC00, Irqs);

    let mut buf = [0u32; 4];
    let src = pac::GPT323.gtcnt().as_ptr() as *const u32;
    // Safety: GTCNT is a 32-bit register.
    let r = with_timeout(Duration::from_millis(1), unsafe { dma.read(GPT3_OVF, src, &mut buf) }).await;
    defmt::assert!(r.is_err(), "the transfer completed without its event");

    let ch = pac::DMAC00;
    let dmcnt = ch.dmcnt().read().0;
    let dmsts = ch.dmsts().read().0;
    let delsr = unsafe { DELSR0.read_volatile() };
    defmt::info!(
        "after drop: DMCNT {=u8:#x}, DMSTS {=u8:#x}, DELSR0 {=u32:#x}",
        dmcnt,
        dmsts,
        delsr
    );
    defmt::assert_eq!(dmcnt & 1, 0, "DTE still set");
    defmt::assert_eq!(dmsts & 0x80, 0, "channel still active");
    defmt::assert_eq!(delsr & 0x3FF, 0, "trigger still linked");

    let a = [1u32, 2, 3, 4];
    let mut b = [0u32; 4];
    dma.memcpy(&a, &mut b).await;
    defmt::assert_eq!(a, b);
    embassy_ra_tests::pass()
}

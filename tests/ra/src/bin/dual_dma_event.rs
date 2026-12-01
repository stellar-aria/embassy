#![no_std]
#![no_main]

//! Event-paced DMA on the M33: GPT322's overflow triggers a DMAC1 channel (the event must be routed
//! to CPU1's side, ICU_COMMON.INTSELR).

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::cpu::start_secondary;
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use embassy_time::Timer;
use panic_probe as _;
use ra_test_mailbox::mailbox;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let m = mailbox();
    m.clear();
    let _p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    defmt::unwrap!(start_secondary(0x2210_0000));
    Timer::after_millis(100).await;
    if let Some((file, line)) = m.panic_location() {
        defmt::panic!("M33 panicked at {=str}:{=u32}", file, line);
    }
    defmt::assert!(
        m.stage.load(core::sync::atomic::Ordering::SeqCst) >= 1,
        "the M33 never reported"
    );
    defmt::assert_eq!(m.value(0), 1, "the M33's event-paced read never completed");
    defmt::assert_eq!(m.value(1), 1, "the M33's samples weren't taken at overflows");
    embassy_ra_tests::pass()
}

#![no_std]
#![no_main]

//! An ICU event bound on one core can't be bound on the other: binding it there would reroute
//! its interrupt (ICU_COMMON.INTSELR) and silently stop the first core's driver. The M33 tries
//! the M85 time driver's GPT320 overflow and is refused, naming CPU0; the M85's timer still runs.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::cpu::start_secondary;
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use embassy_time::{Duration, Timer, with_timeout};
use panic_probe as _;
use ra_test_mailbox::mailbox;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let m = mailbox();
    m.clear();
    let _p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    defmt::unwrap!(start_secondary(0x2210_0000));
    Timer::after_millis(50).await;
    if let Some((file, line)) = m.panic_location() {
        defmt::panic!("M33 panicked at {=str}:{=u32}", file, line);
    }
    defmt::assert!(
        m.stage.load(core::sync::atomic::Ordering::SeqCst) >= 1,
        "the M33 never reported"
    );
    defmt::assert_eq!(m.value(0), 1, "the M33 could bind GPT0_OVF");
    // GPT320 overflows every 68.7 s; the half-period compare (CCMPB) and alarms must still come
    // here. A 10 ms timer completing shows the M85's routing is intact.
    defmt::unwrap!(with_timeout(Duration::from_millis(100), Timer::after_millis(10)).await);
    embassy_ra_tests::pass()
}

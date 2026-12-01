#![no_std]
#![no_main]

//! Each core runs its own time driver (M85: GPT320, M33: GPT321) and executor; a 10 ms timer on
//! each, at the same time, takes 10 ms.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::cpu::start_secondary;
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use embassy_time::Timer;
use panic_probe as _;
use ra_test_mailbox::mailbox;

fn check_m33(stage: u32) {
    let m = mailbox();
    if let Some((file, line)) = m.panic_location() {
        defmt::panic!("M33 panicked at {=str}:{=u32}", file, line);
    }
    defmt::assert!(
        m.stage.load(core::sync::atomic::Ordering::SeqCst) >= stage,
        "the M33 never reached stage {=u32}",
        stage
    );
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let m = mailbox();
    m.clear();
    let _p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();
    defmt::unwrap!(start_secondary(0x2210_0000));
    Timer::after_millis(50).await;
    check_m33(1);

    m.set_value(15, 1);
    let c0 = embassy_ra_tests::cycles();
    Timer::after_millis(10).await;
    let us = embassy_ra_tests::cycles().wrapping_sub(c0) / 1000;
    Timer::after_millis(20).await;
    check_m33(2);

    defmt::info!(
        "10 ms timers: M85 (GPT320) {=u32} us, M33 (GPT321) {=u32} us",
        us,
        m.value(0)
    );
    defmt::assert!((9_950..=10_050).contains(&us));
    defmt::assert!((9_950..=10_050).contains(&m.value(0)));
    embassy_ra_tests::pass()
}

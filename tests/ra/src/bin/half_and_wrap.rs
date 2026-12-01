#![no_std]
#![no_main]

//! The time driver's period count across the counter's half (compare B, IEL1) and its wrap
//! (overflow, IEL0), and the alarm armed by `next_period` for an alarm set more than 3/4 of a
//! counter lap ahead.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::pac::Interrupt;
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use embassy_ra::time_driver::{__test_period, __test_set_counter};
use embassy_time::{Instant, Timer};
use panic_probe as _;

const MS: u64 = 62_500;
/// The driver arms the alarm compare once the alarm is within 3/4 of a lap of a period start.
const ARM_AHEAD: u64 = 3 << 30;

/// Cross the next half or wrap, 1 ms after `counter`, and check the period moved by one and time
/// moved forward by about 5 ms.
async fn cross(counter: u32) {
    __test_set_counter(counter);
    let p0 = __test_period();
    let t0 = Instant::now();
    Timer::after_millis(5).await;
    let p1 = __test_period();
    let dt = Instant::now().as_ticks() - t0.as_ticks();
    defmt::info!(
        "counter {=u32:#010x}: period {=u32} -> {=u32}, {=u64} ticks",
        counter,
        p0,
        p1,
        dt
    );
    defmt::assert_eq!(p1, p0 + 1, "the period event did not arrive");
    defmt::assert!((4 * MS + MS * 9 / 10..=5 * MS + MS / 10).contains(&dt));
}

#[embassy_executor::task]
async fn far_alarm(at: Instant) {
    Timer::at(at).await;
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let _p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();

    // Half (period even -> odd), then wrap (odd -> even).
    cross(0x7FFF_FFFF - MS as u32).await;
    defmt::assert_eq!(__test_period() & 1, 1);
    cross(0xFFFF_FFFF - MS as u32).await;
    defmt::assert_eq!(__test_period() & 1, 0);

    // An alarm just over ARM_AHEAD away, set 1 ms before the half: too far to arm now, armed by
    // the half's `next_period`.
    __test_set_counter(0x7FFF_FFFF - MS as u32);
    let at = Instant::from_ticks(Instant::now().as_ticks() + ARM_AHEAD + MS / 2);
    spawner.spawn(far_alarm(at).unwrap());
    // Yield so the task runs and queues its timer. (A zero-length timer completes without
    // yielding.) Once this short one fires, the far one is the driver's alarm.
    Timer::after_micros(50).await;
    let armed_before = cortex_m::peripheral::NVIC::is_enabled(Interrupt::IEL2);
    let c0 = embassy_ra_tests::cycles();
    while embassy_ra_tests::cycles().wrapping_sub(c0) < 3_000_000 {} // 3 ms at 1 GHz
    let armed_after = cortex_m::peripheral::NVIC::is_enabled(Interrupt::IEL2);
    defmt::info!(
        "far alarm: armed before the half {=bool}, after {=bool}",
        armed_before,
        armed_after
    );
    defmt::assert!(!armed_before && armed_after);

    embassy_ra_tests::pass()
}

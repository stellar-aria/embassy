#![no_std]
#![no_main]

//! An alarm that falls across the 32-bit GPT320 counter wrap (every 68.7 s at 62.5 MHz) still
//! fires on time.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use embassy_time::{Instant, Timer};
use panic_probe as _;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let _p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();

    // 1 ms (62 500 ticks) before the counter wraps.
    embassy_ra::time_driver::__test_set_counter(0xFFFF_FFFF - 62_500);
    let before = Instant::now();
    defmt::info!("before: {=u64} ticks", before.as_ticks());

    let c0 = embassy_ra_tests::cycles();
    Timer::after_millis(5).await;
    let c1 = embassy_ra_tests::cycles();
    let us = c1.wrapping_sub(c0) / 1000;
    let after = Instant::now();
    defmt::info!(
        "Timer::after_millis(5) across the wrap took {=u32} us; after: {=u64} ticks",
        us,
        after.as_ticks()
    );

    defmt::assert!((4_900..=5_100).contains(&us));
    defmt::assert!(after > before);
    embassy_ra_tests::pass()
}

#![no_std]
#![no_main]

//! The GPT320 time driver: `Timer::after_millis(100)` against DWT CYCCNT at 1 GHz, and
//! `Instant::now()` monotonic.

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

    let c0 = embassy_ra_tests::cycles();
    Timer::after_millis(100).await;
    let c1 = embassy_ra_tests::cycles();
    let us = c1.wrapping_sub(c0) / 1000; // 1000 cycles per µs at 1 GHz
    defmt::info!("Timer::after_millis(100) took {=u32} us", us);
    defmt::assert!((99_500..=100_500).contains(&us));

    let mut last = Instant::now();
    for _ in 0..1000 {
        let now = Instant::now();
        defmt::assert!(now >= last, "Instant::now() went backwards");
        last = now;
    }
    embassy_ra_tests::pass()
}

#![no_std]
#![no_main]

//! M33 half of dual_time: the GPT321 time driver, timed with the M33's own DWT at 250 MHz.

use embassy_executor::Spawner;
use embassy_ra_tests_m33 as _;
use embassy_time::Timer;
use ra_test_mailbox::mailbox;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let _p = embassy_ra::init_secondary();
    let m = mailbox();
    let mut cp = unsafe { cortex_m::Peripherals::steal() };
    cp.DCB.enable_trace();
    cp.DWT.set_cycle_count(0);
    cp.DWT.enable_cycle_counter();
    m.set_stage(1);
    while m.value(15) != 1 {
        core::hint::spin_loop();
    }

    let c0 = cortex_m::peripheral::DWT::cycle_count();
    Timer::after_millis(10).await;
    let c1 = cortex_m::peripheral::DWT::cycle_count();
    m.set_value(0, c1.wrapping_sub(c0) / 250); // µs at CPUCLK1 = 250 MHz
    m.set_stage(2);
    loop {
        Timer::after_secs(1).await;
    }
}

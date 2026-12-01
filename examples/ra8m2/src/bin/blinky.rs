#![no_std]
#![no_main]

//! Blink LED1 (P600) on an EK-RA8M2 every 250 ms, with the M85 at 1 GHz.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::gpio::{Drive, Level, Output};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use embassy_time::Timer;
use panic_probe as _;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut led = Output::new(p.P600, Level::Low, Drive::Low);

    let mut count: u32 = 0;
    loop {
        led.toggle();
        count += 1;
        defmt::info!("blink {=u32}, LED1 {=bool}", count, led.is_set_high());
        Timer::after_millis(250).await;
    }
}

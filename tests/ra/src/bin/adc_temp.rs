#![no_std]
#![no_main]

//! The die temperature from the temperature sensor and its factory calibration (55.3.1): sane
//! calibration values, 10–85 °C, steady.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::adc::{Adc, CalPoint, Config, Temperature};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use embassy_time::Timer;
use panic_probe as _;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut adc = Adc::new_blocking(p.ADC_B, Config::default());
    let (cal_m40, cal_high) = Temperature::calibration();
    defmt::info!("CAL-40 {}, CAL105 {}", cal_m40, cal_high);
    defmt::assert!(cal_m40 > 0 && cal_m40 < cal_high && cal_high < 4096);
    defmt::info!(
        "TEMPRCR {:x} TEMPRLR {:x} before",
        embassy_ra::pac::SYSC.temprcr().read().0,
        embassy_ra::pac::SYSC.temprlr().read().0
    );
    let t = Temperature::new(p.TSN, CalPoint::C105);
    // Fig 6.7, "TSN is used as sensor but not reset": the latch is closed first (TEMPRCR.TSNKEEP).
    defmt::assert_eq!(
        embassy_ra::pac::SYSC.temprcr().read().0 & (1 << 3),
        1 << 3,
        "TSNKEEP not set"
    );
    let a = adc.blocking_temperature(&t).unwrap();
    Timer::after_millis(10).await;
    let b = adc.blocking_temperature(&t).unwrap();
    defmt::info!("die {} °C, {} °C", a, b);
    defmt::assert!((10.0..=85.0).contains(&a), "{} °C", a);
    defmt::assert!((a - b).abs() < 3.0, "{} then {} °C", a, b);
    embassy_ra_tests::pass()
}

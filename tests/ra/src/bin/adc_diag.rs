#![no_std]
#![no_main]

//! ADC self-diagnosis (53.3.11, Tables 53.19/53.20): each unit converts its built-in 0, −full-scale
//! and +full-scale voltages close to 0x0000, 0x8000 and 0x7FFF (16-bit signed), after the
//! constructor's self-calibration.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::adc::{Adc, Config, Diag, Unit};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use panic_probe as _;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut adc = Adc::new_blocking(p.ADC_B, Config::default());
    for unit in [Unit::Adc0, Unit::Adc1] {
        let zero = adc.blocking_self_diagnosis(unit, Diag::Zero).unwrap();
        let neg = adc.blocking_self_diagnosis(unit, Diag::NegativeFull).unwrap();
        let pos = adc.blocking_self_diagnosis(unit, Diag::PositiveFull).unwrap();
        defmt::info!("{}: zero {}, -full {}, +full {}", unit, zero, neg, pos);
        defmt::assert!((zero as i32).abs() <= 256, "{}: zero {}", unit, zero);
        defmt::assert!(neg as i32 <= -32768 + 256, "{}: -full {}", unit, neg);
        defmt::assert!(pos as i32 >= 32767 - 256, "{}: +full {}", unit, pos);
    }
    embassy_ra_tests::pass()
}

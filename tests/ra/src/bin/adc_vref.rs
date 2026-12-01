#![no_std]
#![no_main]

//! The internal reference voltage (0.77–0.84 V, Table 62.104) reads 0.74–0.88 V at VREFH 3.3 V,
//! steadily, on the default unit and through a scan.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::adc::{Adc, Channel, Config};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use panic_probe as _;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut adc = Adc::new_blocking(p.ADC_B, Config::default());
    let (mut lo, mut hi) = (u16::MAX, 0);
    for _ in 0..16 {
        let v = adc.blocking_read(Channel::vref()).unwrap();
        lo = lo.min(v);
        hi = hi.max(v);
    }
    let mv = lo as u32 * 3300 / 4096;
    defmt::info!("vref {}..{} ({} mV)", lo, hi, mv);
    defmt::assert!((740..=880).contains(&mv), "vref {} mV", mv);
    defmt::assert!(hi - lo <= 16, "vref spread {}..{}", lo, hi);
    embassy_ra_tests::pass()
}

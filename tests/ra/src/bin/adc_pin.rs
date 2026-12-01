#![no_std]
#![no_main]

//! An analog pin: routed for the ADC (ASEL 1, PMR 0, PDR 0, PSEL 0, 20.6) while held and back to
//! its reset state after; converting it, alone and in a scan with internal channels.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::adc::{Adc, AnalogPin, CalPoint, Channel, Config, Temperature};
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;

/// PmnPFS without PIDR (bit 1), the read-only input level.
fn pfs(port: usize, pin: usize) -> u32 {
    pac::PFS.pfs(port * 16 + pin).read().0 & !(1 << 1)
}

const ASEL: u32 = 1 << 15;
const PMR: u32 = 1 << 16;
const PDR: u32 = 1 << 2;
const PSEL: u32 = 0x1F << 24;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut adc = Adc::new_blocking(p.ADC_B, Config::default());
    let before = pfs(0, 0);
    {
        let pin = AnalogPin::new(p.P000.reborrow());
        defmt::assert_eq!(pfs(0, 0) & (ASEL | PMR | PDR | PSEL), ASEL);
        let v = adc.blocking_read(pin.channel()).unwrap();
        defmt::info!("AN000 (unconnected): {}", v);

        let _t = Temperature::new(p.TSN.reborrow(), CalPoint::C105);
        let mut out = [0u16; 3];
        adc.blocking_read_many(&[Channel::vref(), Channel::temperature(), pin.channel()], &mut out)
            .unwrap();
        let alone = adc.blocking_read(Channel::vref()).unwrap();
        defmt::info!("scan {}, vref alone {}", out, alone);
        defmt::assert!((out[0] as i32 - alone as i32).abs() <= 16);
        defmt::assert!(out[1] > 0 && out[1] < 4095);
    }
    defmt::assert_eq!(pfs(0, 0), before);
    defmt::assert_eq!(before, 0);
    embassy_ra_tests::pass()
}

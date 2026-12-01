#![no_std]
#![no_main]

//! Configuring a pin must leave the PFS write protect locked: PWPR.B0WI = 1, PFSWE = 0.

use cortex_m_rt::entry;
use defmt_rtt as _;
use embassy_ra::gpio::{Drive, Level, Output};
use embassy_ra::pac;
use panic_probe as _;

const PFSWE: u8 = 1 << 6;
const B0WI: u8 = 1 << 7;

#[entry]
fn main() -> ! {
    // The test crate enables the GPT320 time driver, which needs the 1 GHz clock plan.
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(embassy_ra::rcc::Config::pll_1ghz(
        embassy_ra::time::Hertz::mhz(24),
    )));
    let _led = Output::new(p.P600, Level::Low, Drive::Low);

    let pwpr = pac::PFS.pwpr_s().read().0;
    defmt::info!("PWPR_S = {=u8:#04x}", pwpr);
    defmt::assert_eq!(pwpr & (B0WI | PFSWE), B0WI);

    // And the configuration landed: P600 is a general I/O output (PMR = 0, PDR = 1).
    let pfs = pac::PFS.pfs(6 * 16).read().0;
    defmt::info!("P600PFS = {=u32:#010x}", pfs);
    defmt::assert_eq!(pfs & (1 << 16), 0);
    embassy_ra_tests::pass()
}

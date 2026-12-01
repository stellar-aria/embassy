#![no_std]
#![no_main]

use cortex_m_rt::entry;
use defmt_rtt as _;
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use panic_probe as _;

#[entry]
fn main() -> ! {
    let _p = embassy_ra::init(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::check_1ghz();
    embassy_ra_tests::pass()
}

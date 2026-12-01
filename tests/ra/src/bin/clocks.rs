#![no_std]
#![no_main]

use cortex_m_rt::entry;
use defmt_rtt as _;
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use panic_probe as _;

#[entry]
fn main() -> ! {
    let _p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    // The caches were off (reset state); init must leave them that way.
    let ccr = unsafe { (*cortex_m::peripheral::SCB::PTR).ccr.read() };
    defmt::info!("CCR after init: {=u32:#010x}", ccr);
    defmt::assert_eq!(ccr & (3 << 16), 0, "init turned the caches on");
    embassy_ra_tests::check_1ghz();
    embassy_ra_tests::pass()
}

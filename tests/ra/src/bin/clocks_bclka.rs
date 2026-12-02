#![no_std]
#![no_main]

//! BCLKA for SDRAM under `pll_1ghz_sdram`: PLL2 at 2400 MHz with R /9 = 266.67 MHz and BCLKA =
//! PLL2R /2 (BCKACR.BCKACKSEL = 1010, 9.2.62; BCKADIVCR.BCKACKDIV = 0001, 9.2.58), selected for
//! the external bus and SDCLK (BCKCR.EBCKASEL = 1, 9.2.12); PLL2Q still 480 MHz for USB.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let _p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz_sdram(Hertz::mhz(24))));
    let s = pac::SYSC;
    defmt::assert!(s.oscsf().read().pll2sf(), "PLL2 not locked");
    defmt::assert_eq!(s.bckacr().read().bckacksel(), 0b1010, "BCKACKSEL");
    defmt::assert!(!s.bckacr().read().bckacksrdy() && !s.bckacr().read().bckacksreq(), "switch left open");
    defmt::assert_eq!(s.bckadivcr().read().bckackdiv(), 0b0001, "BCKACKDIV");
    defmt::assert!(s.bckcr().read().ebckasel(), "EBCKASEL");
    defmt::assert_eq!(rcc::clocks().bclka, Hertz(133_333_333));
    defmt::assert_eq!(rcc::sdclk(), Hertz(133_333_333));
    defmt::assert_eq!(rcc::clocks().pll2q, Hertz(480_000_000));
    defmt::assert_eq!(rcc::clocks().cpu0, Hertz(1_000_000_000));
    embassy_ra_tests::pass()
}

#![no_std]
#![no_main]

//! A clock bring-up that meets an SDRAM controller left live (what a program started by a
//! bootloader meets): the controller brought up at SDCLK 120 MHz (BCLKA = PLL2Q / 4, no pins, no
//! SDRAM touched) and leaked live, then the clocks applied again without BCLKA. The bring-up must
//! stop the SDRAM before SDCLK changes (access, refresh, SDCLK off), move BCLKA off PLL2 before
//! the PLLs stop (9.2.62), and leave SDCLK on BCLK (EBCKASEL = 0), not on a BCLKA the clocks no
//! longer report.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::sdram::{BusWidth, Config, Grade, Sdram};
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz_sdram(Hertz::mhz(
        24,
    ))));
    let (bus, sysc) = (pac::BUS, pac::SYSC);
    let sdram = defmt::unwrap!(Sdram::__test_new_without_pins(
        p.SDRAM,
        Config::is42s16320f(Grade::G7, BusWidth::B32)
    ));
    core::mem::forget(sdram);
    defmt::assert!(bus.sdccr().read().exenb() && bus.sdrfen().read().rfen(), "not live");
    defmt::assert_eq!(sysc.bckacr().read().bckacksel(), 0b1001, "BCLKA not on PLL2Q");

    rcc::__test_reapply(rcc::Config::pll_1ghz(Hertz::mhz(24)));

    defmt::assert!(!bus.sdccr().read().exenb(), "access left on");
    defmt::assert!(!bus.sdrfen().read().rfen(), "refresh left on");
    defmt::assert!(!sysc.sdckocr().read().sdckoen(), "SDCLK left on");
    defmt::assert_eq!(sysc.bckacr().read().bckacksel(), 0b0001, "BCLKA not parked on MOCO");
    defmt::assert!(!sysc.bckcr().read().ebckasel(), "SDCLK still on BCLKA");
    let r = sysc.bckacr().read();
    defmt::assert!(!r.bckacksreq() && !r.bckacksrdy(), "switch left open");
    defmt::assert!(sysc.oscsf().read().pllsf(), "PLL1 not relocked");
    embassy_ra_tests::pass()
}

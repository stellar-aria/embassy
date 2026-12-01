#![no_std]
#![no_main]

//! LED1 (P600, active high) as an output, read back through the port input register; switch S1
//! (P009, active low) as an input with the pull-up.

use cortex_m_rt::entry;
use defmt_rtt as _;
use embassy_ra::gpio::{Drive, Input, Level, Output, Pull};
use embassy_ra::pac;
use panic_probe as _;

fn p600_pin_level() -> u32 {
    // PCNTR2.PIDR (bits 15:0): the pin's input level.
    pac::PORT6.pcntr2().read().0 & 1
}

#[entry]
fn main() -> ! {
    // The test crate enables the GPT320 time driver, which needs the 1 GHz clock plan.
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(embassy_ra::rcc::Config::pll_1ghz(
        embassy_ra::time::Hertz::mhz(24),
    )));

    let mut led = Output::new(p.P600, Level::Low, Drive::Low);
    cortex_m::asm::delay(1000);
    defmt::assert_eq!(p600_pin_level(), 0);
    defmt::assert!(led.is_set_low());

    led.set_high();
    cortex_m::asm::delay(1000);
    defmt::assert_eq!(p600_pin_level(), 1);
    defmt::assert!(led.is_set_high());

    led.toggle();
    cortex_m::asm::delay(1000);
    defmt::assert_eq!(p600_pin_level(), 0);

    let s1 = Input::new(p.P009, Pull::Up);
    cortex_m::asm::delay(1000);
    defmt::assert!(s1.is_high(), "S1 reads pressed (or the pull-up is off)");

    embassy_ra_tests::pass()
}

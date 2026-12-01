#![no_std]
#![no_main]

//! The time driver's interrupt priority comes from `Config::time_interrupt_priority`.

use cortex_m_rt::entry;
use defmt_rtt as _;
use embassy_ra::interrupt::typelevel::{IEL0, IEL1, IEL2, Interrupt};
use embassy_ra::interrupt::{InterruptExt, Priority};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use panic_probe as _;

#[entry]
fn main() -> ! {
    let mut config = embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24)));
    config.time_interrupt_priority = Priority::P5;
    let _p = embassy_ra::init_primary(config);
    for (n, p) in [
        IEL0::IRQ.get_priority(),
        IEL1::IRQ.get_priority(),
        IEL2::IRQ.get_priority(),
    ]
    .into_iter()
    .enumerate()
    {
        defmt::assert!(p == Priority::P5, "IEL{=usize} priority is not P5", n);
    }
    embassy_ra_tests::pass()
}

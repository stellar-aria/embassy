#![no_std]
#![no_main]

//! `init` with the stack in the M85's DTCM (as All Tapped Out places it). No TCM access is
//! allowed while VSCR's transition flag is set, so the voltage step must not touch the stack.
//! build.rs links this binary with `_stack_start` at the top of DTCM.

use cortex_m_rt::entry;
use defmt_rtt as _;
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use panic_probe as _;

#[entry]
fn main() -> ! {
    let sp = cortex_m::register::msp::read();
    defmt::info!("SP = {=u32:#010x}", sp);
    defmt::assert!((0x2000_0000..=0x2002_0000).contains(&sp), "stack is not in DTCM");
    let _p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::check_1ghz();
    embassy_ra_tests::pass()
}

#![no_std]
#![no_main]

//! M33 half of dual_start: attach to the primary's shared state and report.

use cortex_m_rt::entry;
use embassy_ra::cpu::Core;
use embassy_ra::rcc;
use embassy_ra_tests_m33 as _;
use ra_test_mailbox::mailbox;

#[entry]
fn main() -> ! {
    let _p = embassy_ra::init_secondary();
    let m = mailbox();
    m.set_value(0, Core::current() as u32);
    m.set_value(1, rcc::clocks().cpu1.0);
    m.set_stage(1);
    loop {
        cortex_m::asm::wfi();
    }
}

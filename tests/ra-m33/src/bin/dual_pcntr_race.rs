#![no_std]
#![no_main]

//! M33 half of dual_pcntr_race: toggle P601's output latch (the pin stays an input, so nothing
//! is driven) while the M85 changes P600's direction, and count read-backs that lost our level.

use cortex_m_rt::entry;
use embassy_ra::gpio::Flex;
use embassy_ra_tests_m33 as _;
use ra_test_mailbox::mailbox;

#[entry]
fn main() -> ! {
    let p = embassy_ra::init_secondary();
    let m = mailbox();
    let mut pin = Flex::new(p.P601);
    m.set_stage(1);
    while m.value(15) != 1 {
        core::hint::spin_loop();
    }
    let mut mismatches = 0u32;
    for _ in 0..100_000 {
        pin.set_high();
        cortex_m::asm::delay(20);
        if !pin.is_set_high() {
            mismatches += 1;
        }
        pin.set_low();
        cortex_m::asm::delay(20);
        if pin.is_set_high() {
            mismatches += 1;
        }
    }
    m.set_value(0, mismatches);
    m.set_stage(2);
    loop {
        cortex_m::asm::wfi();
    }
}

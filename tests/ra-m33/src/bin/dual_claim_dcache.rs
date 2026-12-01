#![no_std]
#![no_main]

//! M33 half of dual_claim.

use cortex_m_rt::entry;
use embassy_ra::claim::{Resource, try_claim};
use embassy_ra::cpu::Core;
use embassy_ra::gpio::{Input, Pull};
use embassy_ra_tests_m33 as _;
use ra_test_mailbox::mailbox;

#[entry]
fn main() -> ! {
    let p = embassy_ra::init_secondary();
    let m = mailbox();

    // P600 is the M85's (its Output).
    let refused = matches!(try_claim(Resource::Pin { port: 6, pin: 0 }), Err(e) if e.owner == Core::Cpu0);
    m.set_value(0, refused as u32);

    // P009 is free: take it.
    let s1 = Input::new(p.P009, Pull::Up);
    m.set_value(1, 1);
    m.set_stage(1);

    // Hand P009 back when the M85 asks.
    while m.value(15) != 1 {
        core::hint::spin_loop();
    }
    drop(s1);
    m.set_stage(2);
    loop {
        cortex_m::asm::wfi();
    }
}

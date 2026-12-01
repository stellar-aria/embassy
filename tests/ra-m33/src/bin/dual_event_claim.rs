#![no_std]
#![no_main]

//! M33 half of dual_event_claim: try to bind the M85 time driver's overflow event to a slot here.

use cortex_m_rt::entry;
use embassy_ra::claim::{ClaimError, Resource};
use embassy_ra::cpu::Core;
use embassy_ra::icu::{Event, Iel, try_bind};
use embassy_ra_tests_m33 as _;
use ra_test_mailbox::mailbox;

#[entry]
fn main() -> ! {
    let _p = embassy_ra::init_secondary();
    let r = try_bind(Iel::IEL7, Event::GPT0_OVF);
    let refused = r
        == Err(ClaimError {
            resource: Resource::Event(0x187),
            owner: Core::Cpu0,
        });
    mailbox().set_value(0, refused as u32);
    mailbox().set_stage(1);
    loop {
        cortex_m::asm::wfi();
    }
}

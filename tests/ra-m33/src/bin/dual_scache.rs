#![no_std]
#![no_main]

//! M33 half of dual_scache: turn the S-Cache on (it covers SHARED), then claim something. The HAL
//! must refuse to use the shared state through the cache: the claim panics, recorded in the
//! mailbox. Reaching stage 1 means it didn't.

use cortex_m_rt::entry;
use embassy_ra::claim::{Resource, try_claim};
use embassy_ra::pac;
use embassy_ra_tests_m33 as _;
use ra_test_mailbox::mailbox;

#[entry]
fn main() -> ! {
    let _p = embassy_ra::init_secondary();
    // SCACTL.ENS (User's Manual 2.16.3.12): S-Cache on.
    unsafe { (pac::CACHE.as_ptr() as *mut u32).byte_add(0x40).write_volatile(1) };
    let _ = try_claim(Resource::Pin { port: 6, pin: 1 });
    mailbox().set_stage(1);
    loop {
        cortex_m::asm::wfi();
    }
}

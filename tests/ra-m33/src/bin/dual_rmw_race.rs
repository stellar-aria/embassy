#![no_std]
#![no_main]

//! M33 half of dual_rmw_race: toggle MSTPCRE.MSTPE28 (GPT3, unused) under the HAL's lock while
//! the M85 toggles MSTPE29, and count read-backs where our bit isn't what we just wrote.

use cortex_m_rt::entry;
use embassy_ra::pac;
use embassy_ra::shared::modify_mstp;
use embassy_ra_tests_m33 as _;
use ra_test_mailbox::mailbox;

const ITERATIONS: u32 = 200_000;

#[entry]
fn main() -> ! {
    let _p = embassy_ra::init_secondary();
    let m = mailbox();
    m.set_stage(1);
    while m.value(15) != 1 {
        core::hint::spin_loop();
    }
    let mut mismatches = 0;
    for _ in 0..ITERATIONS {
        let mut want = false;
        modify_mstp(pac::MSTP.mstpcre(), |w| {
            want = !w.mstpe28();
            w.set_mstpe28(want);
        });
        if pac::MSTP.mstpcre().read().mstpe28() != want {
            mismatches += 1;
        }
    }
    modify_mstp(pac::MSTP.mstpcre(), |w| w.set_mstpe28(true));
    m.set_value(0, mismatches);
    m.set_stage(2);
    loop {
        cortex_m::asm::wfi();
    }
}

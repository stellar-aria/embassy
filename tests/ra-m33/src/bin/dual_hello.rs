#![no_std]
#![no_main]

//! M33 half of dual_hello: report CPUIDR and that it's alive.

use cortex_m_rt::entry;
use embassy_ra_tests_m33 as _;
use ra_test_mailbox::{MAGIC_M33_ALIVE, mailbox};

/// CPU_CTRL.CPUIDR (ch08 2.9.1.11): 0 on CPU0, 1 on CPU1.
const CPUIDR: *const u8 = 0x4000_F078 as *const u8;

#[entry]
fn main() -> ! {
    let m = mailbox();
    m.set_value(0, unsafe { CPUIDR.read_volatile() } as u32);
    m.magic.store(MAGIC_M33_ALIVE, core::sync::atomic::Ordering::SeqCst);
    m.set_stage(1);
    loop {
        cortex_m::asm::wfi();
    }
}

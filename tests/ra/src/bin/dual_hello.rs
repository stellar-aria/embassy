#![no_std]
#![no_main]

//! The two-image runner works: the M33 image downloaded to 0x2210_0000 survives the M85 run's
//! reset, starts from CPU1INITVTOR when CPU1ACTCSR is written, and reports CPUIDR = 1.

use cortex_m_rt::entry;
use defmt_rtt as _;
use embassy_ra::pac;
use panic_probe as _;
use ra_test_mailbox::{MAGIC_M33_ALIVE, mailbox};

const M33_VECTORS: u32 = 0x2210_0000;

#[entry]
fn main() -> ! {
    embassy_ra_tests::start_cycle_counter();
    let m = mailbox();
    m.clear();

    // ch08 2.9.1.7/2.9.1.9: vector table, then KEY 0xA5 + ACTREQ.
    let ctrl = pac::CPU_CTRL;
    ctrl.initvtor(1)
        .write_value(pac::cpu_ctrl::regs::Cpuinitvtor(M33_VECTORS));
    ctrl.actcsr(1).write_value(pac::cpu_ctrl::regs::Cpuactcsr(0xA501));

    // 10 ms at the reset clock (MOCO 8 MHz) is 80 000 cycles; allow plenty.
    let r = ra_test_mailbox::wait_stage(1, 8_000_000, embassy_ra_tests::cycles);
    defmt::info!(
        "stage {=?}, magic {=u32:#010x}, M33 CPUIDR {=u32}, CPU1ACTCSR {=u16:#06x}",
        r,
        m.magic.load(core::sync::atomic::Ordering::SeqCst),
        m.value(0),
        ctrl.actcsr(1).read().0
    );
    defmt::assert!(r.is_ok(), "the M33 never reported");
    defmt::assert_eq!(m.magic.load(core::sync::atomic::Ordering::SeqCst), MAGIC_M33_ALIVE);
    defmt::assert_eq!(m.value(0), 1);
    embassy_ra_tests::pass()
}

#![no_std]
#![no_main]

//! Both cores read-modify-write MSTPCRE at once, each toggling its own bit (M85: MSTPE29, GPT2;
//! M33: MSTPE28, GPT3; both unused) through `shared::modify_mstp`. No update may be lost: every
//! read-back shows the bit its core just wrote.

use cortex_m_rt::entry;
use defmt_rtt as _;
use embassy_ra::cpu::start_secondary;
use embassy_ra::shared::modify_mstp;
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;
use ra_test_mailbox::mailbox;

const ITERATIONS: u32 = 200_000;

fn wait(stage: u32, cycles: u32) {
    let m = mailbox();
    let r = ra_test_mailbox::wait_stage(stage, cycles, embassy_ra_tests::cycles);
    if let Some((file, line)) = m.panic_location() {
        defmt::panic!("M33 panicked at {=str}:{=u32}", file, line);
    }
    defmt::assert!(r.is_ok(), "the M33 never reached stage {=u32}", stage);
}

#[entry]
fn main() -> ! {
    let m = mailbox();
    m.clear();
    let _p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();
    defmt::unwrap!(start_secondary(0x2210_0000));
    wait(1, 100_000_000);

    m.set_value(15, 1);
    let c0 = embassy_ra_tests::cycles();
    let mut mismatches = 0;
    for _ in 0..ITERATIONS {
        let mut want = false;
        modify_mstp(pac::MSTP.mstpcre(), |w| {
            want = !w.mstpe29();
            w.set_mstpe29(want);
        });
        if pac::MSTP.mstpcre().read().mstpe29() != want {
            mismatches += 1;
        }
    }
    let c1 = embassy_ra_tests::cycles();
    modify_mstp(pac::MSTP.mstpcre(), |w| w.set_mstpe29(true));
    wait(2, 4_000_000_000);

    defmt::info!(
        "{=u32} iterations each: M85 mismatches {=u32}, M33 mismatches {=u32}, {=u32} ns per M85 iteration",
        ITERATIONS,
        mismatches,
        m.value(0),
        c1.wrapping_sub(c0) / ITERATIONS
    );
    defmt::assert_eq!(mismatches, 0);
    defmt::assert_eq!(m.value(0), 0);
    embassy_ra_tests::pass()
}

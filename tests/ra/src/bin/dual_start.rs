#![no_std]
#![no_main]

//! `start_secondary` starts the M33, which attaches to the shared state with `init_secondary`;
//! starting it again, or from a misaligned vector table, is refused.

use cortex_m_rt::entry;
use defmt_rtt as _;
use embassy_ra::cpu::{StartError, start_secondary};
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;
use ra_test_mailbox::mailbox;

const M33_VECTORS: u32 = 0x2210_0000;

#[entry]
fn main() -> ! {
    let m = mailbox();
    m.clear();
    // Before init_primary there is no shared state for the M33 to attach to.
    defmt::assert_eq!(start_secondary(M33_VECTORS), Err(StartError::NotInitialized));
    let _p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();

    defmt::assert_eq!(start_secondary(M33_VECTORS + 4), Err(StartError::Misaligned));
    defmt::assert_eq!(start_secondary(M33_VECTORS), Ok(()));
    defmt::assert!(pac::CPU_CTRL.actcsr(1).read().0 & (1 << 7) != 0, "CPU1ACTCSR.ACT is 0");
    defmt::assert_eq!(start_secondary(M33_VECTORS), Err(StartError::AlreadyRunning));

    let r = ra_test_mailbox::wait_stage(1, 100_000_000, embassy_ra_tests::cycles); // 100 ms at 1 GHz
    if let Some((file, line)) = m.panic_location() {
        defmt::panic!("M33 panicked at {=str}:{=u32}", file, line);
    }
    defmt::assert!(r.is_ok(), "the M33 never reported");
    defmt::info!("M33: core {=u32}, cpu1 clock {=u32} Hz", m.value(0), m.value(1));
    defmt::assert_eq!(m.value(0), 1);
    defmt::assert_eq!(m.value(1), 250_000_000);
    embassy_ra_tests::pass()
}

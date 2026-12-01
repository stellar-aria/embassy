#![no_std]
#![no_main]

//! The M33's S-Cache covers the shared state; with it on, the HAL must refuse (panic) rather
//! than read a stale claim table.

use cortex_m_rt::entry;
use defmt_rtt as _;
use embassy_ra::cpu::start_secondary;
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use panic_probe as _;
use ra_test_mailbox::mailbox;

#[entry]
fn main() -> ! {
    let m = mailbox();
    m.clear();
    let _p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();
    defmt::unwrap!(start_secondary(0x2210_0000));
    let c0 = embassy_ra_tests::cycles();
    while embassy_ra_tests::cycles().wrapping_sub(c0) < 100_000_000 {}
    let stage = m.stage.load(core::sync::atomic::Ordering::SeqCst);
    let panic = m.panic_location();
    defmt::info!("M33 stage {=u32}, panic at {=?}", stage, panic);
    defmt::assert_eq!(stage, 0, "the M33 used the shared state with its S-Cache on");
    let (file, _) = defmt::unwrap!(panic, "the M33 neither panicked nor reported");
    defmt::assert!(file.ends_with("shared.rs"), "the M33 panicked elsewhere: {=str}", file);
    embassy_ra_tests::pass()
}

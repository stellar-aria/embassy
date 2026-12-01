#![no_std]
#![no_main]

//! dual_claim with the M85 D-cache on: the shared claim table and the mailbox go through cache
//! maintenance on the M85 side.
//!
//! The runtime claim across cores: a pin one core's driver holds is refused to the other, naming
//! the owner, and dropping the driver frees it. Run twice in a row: the claim table a previous
//! run left in SRAM must not leak into the next (init_primary re-initializes it).

use cortex_m_rt::entry;
use defmt_rtt as _;
use embassy_ra::claim::{ClaimError, Resource, try_claim};
use embassy_ra::cpu::{Core, start_secondary};
use embassy_ra::gpio::{Drive, Level, Output};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use panic_probe as _;
use ra_test_mailbox::mailbox;

const P009: Resource = Resource::Pin { port: 0, pin: 9 };

fn wait(stage: u32) {
    let m = mailbox();
    let r = ra_test_mailbox::wait_stage(stage, 100_000_000, embassy_ra_tests::cycles);
    if let Some((file, line)) = m.panic_location() {
        defmt::panic!("M33 panicked at {=str}:{=u32}", file, line);
    }
    defmt::assert!(r.is_ok(), "the M33 never reached stage {=u32}", stage);
}

#[entry]
fn main() -> ! {
    let m = mailbox();
    m.clear();
    let mut cp = unsafe { cortex_m::Peripherals::steal() };
    cp.SCB.enable_icache();
    cp.SCB.enable_dcache(&mut cp.CPUID);
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();
    let _led = Output::new(p.P600, Level::Low, Drive::Low);

    defmt::unwrap!(start_secondary(0x2210_0000));
    wait(1);
    defmt::info!("M33: P600 refused {=u32}, P009 taken {=u32}", m.value(0), m.value(1));
    defmt::assert_eq!(m.value(0), 1, "the M33 could claim the M85's P600");
    defmt::assert_eq!(m.value(1), 1);

    defmt::assert_eq!(
        try_claim(P009),
        Err(ClaimError {
            resource: P009,
            owner: Core::Cpu1
        })
    );

    m.set_value(15, 1);
    wait(2);
    let r = try_claim(P009);
    defmt::info!("after the M33 dropped P009: {=?}", r);
    defmt::assert_eq!(r, Ok(()), "P009 still held after the M33 dropped it");
    embassy_ra_tests::pass()
}

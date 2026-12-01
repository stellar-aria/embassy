#![no_std]
#![no_main]

//! Pins of one port owned by different cores: the M85 changing P600's direction must not undo
//! the M33's output level on P601 (PCNTR1 holds both cores' PDR and PODR bits).

use cortex_m_rt::entry;
use defmt_rtt as _;
use embassy_ra::cpu::start_secondary;
use embassy_ra::gpio::{Drive, Flex, Pull};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use panic_probe as _;
use ra_test_mailbox::mailbox;

#[entry]
fn main() -> ! {
    let m = mailbox();
    m.clear();
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();
    let mut led = Flex::new(p.P600);
    defmt::unwrap!(start_secondary(0x2210_0000));
    defmt::unwrap!(ra_test_mailbox::wait_stage(1, 100_000_000, embassy_ra_tests::cycles));

    m.set_value(15, 1);
    while m.stage.load(core::sync::atomic::Ordering::SeqCst) < 2 {
        if m.panic_location().is_some() {
            break;
        }
        led.set_as_output(Drive::Low);
        led.set_as_input(Pull::None);
    }
    if let Some((file, line)) = m.panic_location() {
        defmt::panic!("M33 panicked at {=str}:{=u32}", file, line);
    }
    defmt::info!("M33 lost its P601 level {=u32} times out of 200000", m.value(0));
    defmt::assert_eq!(m.value(0), 0);
    embassy_ra_tests::pass()
}

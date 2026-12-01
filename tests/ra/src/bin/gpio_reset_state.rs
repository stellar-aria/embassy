#![no_std]
#![no_main]

//! `Flex::new` takes a pin from whatever state it was left in (analog, IRQ, event output) to plain
//! digital I/O, and dropping it restores the pin's documented reset value, which isn't 0 for
//! P201, P208–P211, P814 and P815 (User's Manual 20.2.5, note 1).

use cortex_m_rt::entry;
use defmt_rtt as _;
use embassy_ra::gpio::{Flex, Pull};
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;

/// PmnPFS without PIDR (bit 1), the read-only input level.
fn pfs(port: usize, pin: usize) -> u32 {
    pac::PFS.pfs(port * 16 + pin).read().0 & !(1 << 1)
}

fn write_pfs(port: usize, pin: usize, v: u32) {
    let pwpr = pac::PFS.pwpr_s();
    pwpr.write_value(pac::pfs::regs::PwprS(0));
    pwpr.write_value(pac::pfs::regs::PwprS(1 << 6));
    pac::PFS.pfs(port * 16 + pin).write_value(pac::pfs::regs::Pfs(v));
    pwpr.write_value(pac::pfs::regs::PwprS(0));
    pwpr.write_value(pac::pfs::regs::PwprS(1 << 7));
}

const ASEL: u32 = 1 << 15;
const ISEL: u32 = 1 << 14;
const EOFR: u32 = 0b11 << 12;

#[entry]
fn main() -> ! {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));

    // P601 left analog with IRQ and event output by "a previous program".
    write_pfs(6, 1, ASEL | ISEL | EOFR);
    let mut pin = Flex::new(p.P601);
    pin.set_as_input(Pull::None);
    let v = pfs(6, 1);
    defmt::info!("P601PFS after Flex::new: {=u32:#010x}", v);
    defmt::assert_eq!(v & (ASEL | ISEL | EOFR), 0, "Flex::new left analog/IRQ/event bits");
    drop(pin);

    let reset = pfs(8, 15);
    defmt::info!(
        "P815PFS at start: {=u32:#010x}, P814 {=u32:#010x}, P208 {=u32:#010x}, P201 {=u32:#010x}",
        reset,
        pfs(8, 14),
        pfs(2, 8),
        pfs(2, 1)
    );
    defmt::assert_eq!(reset, 0x1301_0000, "P815 isn't at its reset value to begin with");
    let pin = Flex::new(p.P815);
    drop(pin);
    let v = pfs(8, 15);
    defmt::info!("P815PFS after drop: {=u32:#010x}", v);
    defmt::assert_eq!(v, 0x1301_0000, "dropping Flex didn't restore P815's reset value");
    embassy_ra_tests::pass()
}

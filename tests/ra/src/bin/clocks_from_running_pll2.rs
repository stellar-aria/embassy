#![no_std]
#![no_main]

//! `init` after another program (a USB bootloader, say) has left PLL2 running from MOSC: MOSC
//! must not be stopped while it feeds PLL2, so `init` must keep a running, matching MOSC.

use cortex_m_rt::entry;
use defmt_rtt as _;
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;

const OSCSF_MOSCSF: u8 = 1 << 3;
const OSCSF_PLL2SF: u8 = 1 << 6;

/// MOSC on, PLL2 from MOSC: 24 MHz / 3 × 200 = 1.6 GHz VCO, outputs /16, system clock untouched.
fn start_pll2() {
    let sysc = pac::SYSC;
    sysc.prcr_s().write_value(pac::sysc::regs::PrcrS(0xA503));
    sysc.momcr().write_value(pac::sysc::regs::Momcr(0x1A));
    sysc.moscwtcr().write_value(pac::sysc::regs::Moscwtcr(0x09));
    sysc.mosccr().write_value(pac::sysc::regs::Mosccr(0));
    while sysc.oscsf().read().0 & OSCSF_MOSCSF == 0 {}

    sysc.pll2ccr().write_value(pac::sysc::regs::Pll2ccr((199 << 8) | 2)); // PL2SRCSEL = 0: MOSC
    sysc.pll2ccr2().write_value(pac::sysc::regs::Pll2ccr2(0x0FFF));
    sysc.pll2cr().write_value(pac::sysc::regs::Pll2cr(0));
    while sysc.oscsf().read().0 & OSCSF_PLL2SF == 0 {}
    sysc.prcr_s().write_value(pac::sysc::regs::PrcrS(0xA500));
    defmt::info!("PLL2 running from MOSC");
}

#[entry]
fn main() -> ! {
    start_pll2();
    let _p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    // init owns PLL1, not PLL2: a PLL2 left running from MOSC must still be locked, so MOSC
    // must not have been stopped under it (prohibited by the MOSCCR description).
    let oscsf = pac::SYSC.oscsf().read().0;
    let mosccr = pac::SYSC.mosccr().read().0;
    defmt::info!("after init: OSCSF={=u8:#04x} MOSCCR={=u8}", oscsf, mosccr);
    defmt::assert!(oscsf & OSCSF_PLL2SF != 0, "PLL2 lost lock");
    embassy_ra_tests::check_1ghz();
    embassy_ra_tests::pass()
}

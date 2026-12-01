#![no_std]
#![no_main]

//! `init` after another program has left PLL1 running and selected: it must drop to MOCO and
//! stop PLL1 before reprogramming it, not hang.

use cortex_m_rt::entry;
use defmt_rtt as _;
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;

/// Bring the chip to PLL1 at a 1.6 GHz VCO (MOSC 24 MHz / 3 × 200), CPUCLK0 = PLL1P / 2 / 2 =
/// 400 MHz, everything else at /8 (PCLKB /16), still on VSCR_2.
fn start_other_pll() {
    let sysc = pac::SYSC;
    sysc.prcr_s().write_value(pac::sysc::regs::PrcrS(0xA503));
    if sysc.mosccr().read().0 & 1 != 0 {
        sysc.momcr().write_value(pac::sysc::regs::Momcr(0x1A));
        sysc.moscwtcr().write_value(pac::sysc::regs::Moscwtcr(0x09));
        sysc.mosccr().write_value(pac::sysc::regs::Mosccr(0));
    }
    while sysc.oscsf().read().0 & (1 << 3) == 0 {}

    sysc.pllcr().write_value(pac::sysc::regs::Pllcr(1));
    while sysc.oscsf().read().0 & (1 << 5) != 0 {}
    sysc.pllccr().write_value(pac::sysc::regs::Pllccr((199 << 8) | 2));
    sysc.pllccr2().write_value(pac::sysc::regs::Pllccr2(0x0551));
    sysc.pllcr().write_value(pac::sysc::regs::Pllcr(0));
    while sysc.oscsf().read().0 & (1 << 5) == 0 {}

    sysc.sckdivcr().write_value(pac::sysc::regs::Sckdivcr(0x3333_3433));
    sysc.sckdivcr2().write_value(pac::sysc::regs::Sckdivcr2(0x3331));
    sysc.sckscr().write_value(pac::sysc::regs::Sckscr(5));
    cortex_m::asm::delay(10_000);
    sysc.prcr_s().write_value(pac::sysc::regs::PrcrS(0xA500));

    let hz = embassy_ra_tests::measure_cpu_hz();
    defmt::info!("before init: CPUCLK0 {=u32} MHz", hz / 1_000_000);
    defmt::assert!((370_000_000..=430_000_000).contains(&hz));
}

#[entry]
fn main() -> ! {
    start_other_pll();
    let _p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::check_1ghz();
    embassy_ra_tests::pass()
}

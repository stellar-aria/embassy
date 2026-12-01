#![no_std]
#![no_main]

//! `init` with the M85 caches already on: they (and MSCR's ICACTIVE/DCACTIVE on chip version A)
//! go off around the voltage change and come back on afterwards.

use cortex_m_rt::entry;
use defmt_rtt as _;
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use panic_probe as _;

const CCR_DC: u32 = 1 << 16;
const CCR_IC: u32 = 1 << 17;

fn ccr() -> u32 {
    unsafe { (*cortex_m::peripheral::SCB::PTR).ccr.read() }
}

#[entry]
fn main() -> ! {
    let mut cp = cortex_m::Peripherals::take().unwrap();
    cp.SCB.enable_icache();
    cp.SCB.enable_dcache(&mut cp.CPUID);
    defmt::assert_eq!(ccr() & (CCR_IC | CCR_DC), CCR_IC | CCR_DC);

    let _p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));

    defmt::info!("CCR after init: {=u32:#010x}", ccr());
    defmt::assert_eq!(ccr() & (CCR_IC | CCR_DC), CCR_IC | CCR_DC);

    // MCUVER (device information area) is 1 on chip version A; MSCR (CM85, 0xE001_E000)
    // ICACTIVE[13]/DCACTIVE[12] must be back on after init.
    let mcuver = unsafe { (0x02C1_EC48 as *const u8).read_volatile() };
    let mscr = unsafe { (0xE001_E000 as *const u32).read_volatile() };
    defmt::info!("MCUVER={=u8} MSCR={=u32:#010x}", mcuver, mscr);
    if mcuver == 1 {
        defmt::assert_eq!(mscr & (3 << 12), 3 << 12);
    }
    embassy_ra_tests::check_1ghz();
    embassy_ra_tests::pass()
}

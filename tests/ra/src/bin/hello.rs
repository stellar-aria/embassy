#![no_std]
#![no_main]

use cortex_m_rt::entry;
use defmt_rtt as _;
use panic_probe as _;

#[entry]
fn main() -> ! {
    defmt::info!("hello from the M85");

    // CPUID (Armv8-M ARM, B3.2.3); part number 0xD23 is the Cortex-M85.
    let cpuid = unsafe { core::ptr::read_volatile(0xE000_ED00 as *const u32) };
    let partno = (cpuid >> 4) & 0xFFF;
    defmt::info!("CPUID = {=u32:#010x}", cpuid);
    defmt::assert_eq!(partno, 0xD23);

    embassy_ra_tests::pass()
}

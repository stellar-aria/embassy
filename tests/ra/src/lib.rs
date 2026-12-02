#![no_std]

// Every test links the HAL, which links the metapac's vector table and device.x.
use cortex_m::peripheral::syst::SystClkSource;
use embassy_ra as _;

pub mod usb_echo;

/// Ends a hardware test successfully: logs `Test OK`, then exits through semihosting
/// (a `bkpt 0xAB` SYS_EXIT) so `probe-rs run` returns 0. A panic ends in panic-probe's
/// plain `bkpt`, which `probe-rs run` reports as a failure.
pub fn pass() -> ! {
    defmt::info!("Test OK");
    cortex_m_semihosting::debug::exit(cortex_m_semihosting::debug::EXIT_SUCCESS);
    loop {
        cortex_m::asm::bkpt();
    }
}

/// Start DWT CYCCNT (CPUCLK0 cycles).
pub fn start_cycle_counter() {
    let mut cp = unsafe { cortex_m::Peripherals::steal() };
    cp.DCB.enable_trace();
    cortex_m::peripheral::DWT::unlock();
    cp.DWT.set_cycle_count(0);
    cp.DWT.enable_cycle_counter();
}

pub fn cycles() -> u32 {
    cortex_m::peripheral::DWT::cycle_count()
}

/// Measure CPUCLK0 against SysTick on its external reference clock, which on the RA8M2 is
/// MOCO / 8 = 1 MHz (±MOCO tolerance), over 100 000 reference ticks.
pub fn measure_cpu_hz() -> u32 {
    const TICKS: u32 = 100_000;
    const REF_HZ: u32 = 1_000_000;
    let mut cp = unsafe { cortex_m::Peripherals::steal() };
    start_cycle_counter();
    let syst = &mut cp.SYST;
    syst.disable_counter();
    syst.set_clock_source(SystClkSource::External);
    syst.set_reload(0x00FF_FFFF);
    syst.clear_current();
    syst.enable_counter();
    // The counter reloads to 0xFF_FFFF on its first tick; wait for that so we start on an edge.
    while cortex_m::peripheral::SYST::get_current() != 0x00FF_FFFF {}
    let c0 = cycles();
    while 0x00FF_FFFF - cortex_m::peripheral::SYST::get_current() < TICKS {}
    let c1 = cycles();
    syst.disable_counter();
    ((c1.wrapping_sub(c0)) as u64 * REF_HZ as u64 / TICKS as u64) as u32
}

/// The checks shared by the clock tests: the 1 GHz register values, the measured CPU clock,
/// and the recorded clocks.
pub fn check_1ghz() {
    use embassy_ra::pac;
    let sysc = pac::SYSC;
    let sckscr = sysc.sckscr().read().0;
    let sckdivcr = sysc.sckdivcr().read().0;
    let sckdivcr2 = sysc.sckdivcr2().read().0;
    let vscr = sysc.vscr().read().0;
    defmt::info!(
        "SCKSCR={=u8} SCKDIVCR={=u32:#010x} SCKDIVCR2={=u16:#06x} VSCR={=u8:#04x}",
        sckscr,
        sckdivcr,
        sckdivcr2,
        vscr
    );
    defmt::assert_eq!(sckscr, 5);
    defmt::assert_eq!(sckdivcr, 0x3223_3432);
    defmt::assert_eq!(sckdivcr2, 0x2220);
    defmt::assert_eq!(vscr & 0x07, 1);

    let hz = measure_cpu_hz();
    defmt::info!("CPUCLK0 measured: {=u32} MHz", hz / 1_000_000);
    defmt::assert!((940_000_000..=1_060_000_000).contains(&hz), "CPUCLK0 {=u32} Hz", hz);
    defmt::assert_eq!(embassy_ra::rcc::clocks().cpu0, embassy_ra::time::Hertz(1_000_000_000));
}

/// A flash offset inside the OSPI test region (Kate, 2026-12-01: the top 1 MB of the EK-RA8M2's
/// 64 MB flash, offsets 0x03F0_0000–0x03FF_FFFF). Panics outside it, so no test touches the rest.
pub fn ospi_region(offset: u32) -> u32 {
    assert!(
        (0x03F0_0000..0x0400_0000).contains(&offset),
        "flash offset {:#x} is outside the OSPI test region",
        offset
    );
    offset
}

/// [`ospi_region`] for a range `[from, to)`.
pub fn ospi_range(from: u32, to: u32) -> (u32, u32) {
    ospi_region(from);
    ospi_region(to - 1);
    (from, to)
}

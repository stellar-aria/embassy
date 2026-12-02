#![no_std]
#![no_main]

//! The SDRAM controller with no SDRAM (the EK-RA8M2 has none): brought up for two IS42S16320F-7 on
//! a 32-bit bus at SDCLK 120 MHz (BCLKA), no pins routed, D-cache on. The setting procedure
//! (Fig 15.48) completes, refresh and access are on, a self-refresh round trip (Fig 15.49) flips
//! SFEN and EXENB, BCLKA is refused while the SDRAM is live, dropping it turns SDCLK off, and a
//! second bring-up in the same reset is refused (write-once registers, 15.3.17). The SDRAM area
//! (0x6800_0000) is never touched.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::sdram::{BusWidth, Config, Error, Grade, Sdram};
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz_sdram(Hertz::mhz(
        24,
    ))));
    let bus = pac::BUS;
    let mut cp = unsafe { cortex_m::Peripherals::steal() };
    cp.SCB.enable_dcache(&mut cp.CPUID);
    let p_sdram = unsafe { p.SDRAM.clone_unchecked() };
    let sdram = defmt::unwrap!(Sdram::__test_new_without_pins(
        p.SDRAM,
        Config::is42s16320f(Grade::G7, BusWidth::B32)
    ));
    defmt::assert!(pac::SYSC.sdckocr().read().sdckoen(), "SDCLK off");
    defmt::assert!(bus.sdrfen().read().rfen(), "refresh off");
    defmt::assert!(bus.sdccr().read().exenb(), "access off");
    defmt::assert_eq!(bus.sdccr().read().bsize(), 0b01, "32-bit bus");
    let s = bus.sdsr().read();
    defmt::assert!(!s.mrsst() && !s.inist() && !s.srfst(), "status not clear");
    // CL2 for -7 at 120 MHz; the refresh interval 936 + 1 cycles.
    defmt::assert_eq!(rcc::sdclk(), Hertz(120_000_000));
    defmt::assert_eq!(bus.sdtr().read().cl(), 2);
    defmt::assert_eq!(bus.sdrfcr().read().rfc(), 936);
    defmt::assert_eq!(sdram.size(), 128 << 20);
    defmt::assert!(
        !embassy_ra::sdram::__test_may_switch_bclka(),
        "BCLKA switch allowed with SDRAM on"
    );

    let mut sdram = sdram;
    {
        let _sleep = defmt::unwrap!(sdram.enter_self_refresh());
        defmt::assert!(bus.sdself().read().sfen(), "self-refresh not entered");
        defmt::assert!(!bus.sdccr().read().exenb(), "access on in self-refresh");
    }
    defmt::assert!(!bus.sdself().read().sfen(), "self-refresh not left");
    defmt::assert!(bus.sdccr().read().exenb(), "access not back");

    drop(sdram);
    defmt::assert!(!bus.sdccr().read().exenb(), "access left on");
    defmt::assert!(!bus.sdrfen().read().rfen(), "refresh left on");
    defmt::assert!(!pac::SYSC.sdckocr().read().sdckoen(), "SDCLK left on");
    defmt::assert!(
        embassy_ra::sdram::__test_may_switch_bclka(),
        "BCLKA still refused after drop"
    );
    defmt::assert_eq!(
        Sdram::__test_new_without_pins(p_sdram, Config::is42s16320f(Grade::G7, BusWidth::B32)).err(),
        Some(Error::AlreadyInitialized)
    );
    embassy_ra_tests::pass()
}

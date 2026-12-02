#![no_std]
#![no_main]

//! Code executed straight from the EK-RA8M2's OSPI flash through the memory map (XIP), in 1S and
//! in 8D, with the I-cache on: a function programmed into flash returns 42, then the same flash
//! reprogrammed with another function returns 82 (prefetch buffer, D-cache and I-cache all dropped
//! after the program). And 8D reads through the map are at least 8× as fast as 1S (cache-line fills).

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::ospi::flash::{Calibration, Mx25lw51245g, OspiFlash};
use embassy_ra::ospi::{Config, Ospi};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use embassy_ra_tests::{ospi_range, ospi_region};
use embedded_storage::nor_flash::NorFlash;
use panic_probe as _;

/// `adds r0, r0, #1; bx lr`, NOP-padded to 16 bytes (Thumb, little-endian halfwords).
const PLUS_ONE: [u8; 16] = [
    0x40, 0x1C, 0x70, 0x47, 0x00, 0xBF, 0x00, 0xBF, 0x00, 0xBF, 0x00, 0xBF, 0x00, 0xBF, 0x00, 0xBF,
];
/// `lsls r0, r0, #1; bx lr`, NOP-padded.
const TIMES_TWO: [u8; 16] = [
    0x40, 0x00, 0x70, 0x47, 0x00, 0xBF, 0x00, 0xBF, 0x00, 0xBF, 0x00, 0xBF, 0x00, 0xBF, 0x00, 0xBF,
];

fn call(flash: &OspiFlash<'_, Mx25lw51245g>, offset: u32, x: u32) -> u32 {
    // Safety: Thumb code just programmed at `offset`, in the executable map window.
    let f: extern "C" fn(u32) -> u32 = unsafe { core::mem::transmute((flash.map_addr(offset) | 1) as usize) };
    f(x)
}

/// MB/s reading 64 KB through the map: one load per 32-byte line with the D-cache on (each a
/// line fill from the bus; the range dropped from the cache first), so the bus is measured rather
/// than the CPU's round trip per uncached load.
fn read_rate(flash: &OspiFlash<'_, Mx25lw51245g>, offset: u32) -> u32 {
    let mut cp = unsafe { cortex_m::Peripherals::steal() };
    let base = flash.map_addr(offset) as *const u32;
    cp.SCB.enable_dcache(&mut cp.CPUID);
    // Safety: the map window's lines; nothing there is dirty (the CPU never writes it cached).
    unsafe { cp.SCB.invalidate_dcache_by_address(base as usize, 65536) };
    let c0 = embassy_ra_tests::cycles();
    let mut sum = 0u32;
    for i in (0..16384).step_by(8) {
        // Safety: inside the device's map window.
        sum = sum.wrapping_add(unsafe { base.add(i).read_volatile() });
    }
    let cycles = embassy_ra_tests::cycles().wrapping_sub(c0);
    cp.SCB.clean_invalidate_dcache(&mut cp.CPUID);
    cp.SCB.disable_dcache(&mut cp.CPUID);
    core::hint::black_box(sum);
    (65536u64 * 1000 / cycles as u64) as u32 // bytes per ns × 1000 at 1 GHz = MB/s
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();
    let mut cp = unsafe { cortex_m::Peripherals::steal() };
    cp.SCB.enable_icache();
    let ospi = Ospi::new_with_reset(
        p.OSPI0_B,
        p.P808,
        p.P104,
        p.P100,
        p.P803,
        p.P103,
        p.P101,
        p.P102,
        p.P800,
        p.P802,
        p.P804,
        p.P801,
        p.P106,
        Config::default(),
    );
    let mut flash = OspiFlash::new(ospi, Mx25lw51245g).unwrap();
    let code = ospi_region(0x03F2_0000);
    let (a, b) = ospi_range(code, code + 0x1000);
    let mut rates = [0u32; 2];
    for (i, d8) in [false, true].into_iter().enumerate() {
        if d8 {
            flash
                .enter_d8(Calibration {
                    pattern_offset: ospi_region(0x03FF_F000),
                })
                .unwrap();
        }
        flash.erase(a, b).unwrap();
        flash.write(code, &PLUS_ONE).unwrap();
        defmt::assert_eq!(call(&flash, code, 41), 42, "8D: {}", d8);
        flash.erase(a, b).unwrap();
        flash.write(code, &TIMES_TWO).unwrap();
        defmt::assert_eq!(call(&flash, code, 41), 82, "after reprogramming, 8D: {}", d8);
        rates[i] = read_rate(&flash, ospi_region(0x03F0_0000));
        defmt::info!("{}: {} MB/s through the map", if d8 { "8D" } else { "1S" }, rates[i]);
    }
    defmt::assert!(rates[1] >= 8 * rates[0], "8D {} MB/s vs 1S {} MB/s", rates[1], rates[0]);
    embassy_ra_tests::pass()
}

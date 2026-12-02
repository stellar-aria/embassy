#![no_std]
#![no_main]

//! Programs with the D-cache on under an application MPU configuration: the MPU enabled without
//! the default map for privileged code (PRIVDEFENA = 0), regions for code/RAM/peripherals, and one
//! region already covering the whole OSPI window (as an XIP application sets up). The driver's
//! uncached window must coexist with it (no overlapping-region fault), and the application's
//! regions must be as they were afterwards.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::ospi::flash::{Mx25lw51245g, OspiFlash};
use embassy_ra::ospi::{Config, Ospi};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use embassy_ra_tests::{ospi_range, ospi_region};
use embedded_storage::nor_flash::{NorFlash, ReadNorFlash};
use panic_probe as _;

const MPU_CTRL: *mut u32 = 0xE000_ED94 as *mut u32;
const MPU_RNR: *mut u32 = 0xE000_ED98 as *mut u32;
const MPU_RBAR: *mut u32 = 0xE000_ED9C as *mut u32;
const MPU_RLAR: *mut u32 = 0xE000_EDA0 as *mut u32;
const MPU_MAIR0: *mut u32 = 0xE000_EDC0 as *mut u32;

/// Region n over [base, limit] (inclusive, 32-byte granular) with MAIR attribute `attr`, RW,
/// executable unless `xn`.
unsafe fn region(n: u32, base: u32, limit: u32, attr: u32, xn: bool) {
    unsafe {
        MPU_RNR.write_volatile(n);
        MPU_RBAR.write_volatile(base & !31 | xn as u32);
        MPU_RLAR.write_volatile(limit & !31 | attr << 1 | 1);
    }
}

static mut BUF: [u8; 256] = [0; 256];

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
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
    let at = ospi_region(0x03F7_0000);
    let (a, b) = ospi_range(at, at + 0x1000);
    flash.erase(a, b).unwrap();

    // MAIR0: attr0 Normal WBWA (0xFF), attr1 Device-nGnRE (0x04).
    unsafe {
        MPU_CTRL.write_volatile(0);
        MPU_MAIR0.write_volatile(0x04FF);
        region(0, 0x0000_0000, 0x3FFF_FFFF, 0, false); // TCM, MRAM, SRAM: code and data
        region(1, 0x4000_0000, 0x5FFF_FFFF, 1, true); // peripherals
        region(2, 0x8000_0000, 0x9FFF_FFFF, 0, false); // the OSPI window, cacheable, for XIP
        region(3, 0xE000_0000, 0xFFFF_FFFF, 1, true); // system space
        MPU_CTRL.write_volatile(1); // ENABLE, PRIVDEFENA = 0
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
    }
    let rlar_before: [u32; 4] = core::array::from_fn(|n| unsafe {
        MPU_RNR.write_volatile(n as u32);
        MPU_RLAR.read_volatile()
    });
    let mut cp = unsafe { cortex_m::Peripherals::steal() };
    cp.SCB.enable_dcache(&mut cp.CPUID);

    let data: [u8; 256] = core::array::from_fn(|i| (i as u8) ^ 0xC3);
    flash.write(at, &data).unwrap();
    let buf = unsafe { &mut *core::ptr::addr_of_mut!(BUF) };
    flash.read(at, buf).unwrap();
    defmt::assert_eq!(&buf[..], &data[..], "programmed under the application's MPU");

    let rlar_after: [u32; 4] = core::array::from_fn(|n| unsafe {
        MPU_RNR.write_volatile(n as u32);
        MPU_RLAR.read_volatile()
    });
    defmt::assert_eq!(rlar_before, rlar_after, "application MPU regions changed");
    defmt::assert_eq!(unsafe { MPU_CTRL.read_volatile() }, 1, "MPU_CTRL changed");
    cp.SCB.clean_invalidate_dcache(&mut cp.CPUID);
    cp.SCB.disable_dcache(&mut cp.CPUID);
    unsafe { MPU_CTRL.write_volatile(0) };
    embassy_ra_tests::pass()
}

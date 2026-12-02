#![no_std]
#![no_main]

//! Program and erase in 1S-1S-1S on the EK-RA8M2's MX25LW51245G through `embedded-storage`, inside
//! the test region only: erased reads are 0xFF through both `read` and the memory map; a page and a
//! page-crossing write read back both ways; misaligned and out-of-range requests are refused; with
//! the D-cache on, the map shows an erase over data it had cached.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::ospi::flash::{Mx25lw51245g, OspiFlash};
use embassy_ra::ospi::{Config, Ospi};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use embassy_ra_tests::{ospi_range, ospi_region};
use embedded_storage::nor_flash::{NorFlash, NorFlashError, NorFlashErrorKind, ReadNorFlash};
use panic_probe as _;

static mut BUF: [u8; 4096] = [0; 4096];

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();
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
    let buf = unsafe { &mut *core::ptr::addr_of_mut!(BUF) };
    let base = ospi_region(0x03F0_0000);

    let (a, b) = ospi_range(base, base + 0x1000);
    let c0 = embassy_ra_tests::cycles();
    flash.erase(a, b).unwrap();
    defmt::info!("4 KB erase: {} us", embassy_ra_tests::cycles().wrapping_sub(c0) / 1000);
    flash.read(base, buf).unwrap();
    defmt::assert!(buf.iter().all(|&x| x == 0xFF), "erased read");
    defmt::assert!(
        flash.mapped()[base as usize..][..4096].iter().all(|&x| x == 0xFF),
        "erased map"
    );

    let page: [u8; 256] = core::array::from_fn(|i| i as u8 ^ 0x5A);
    flash.write(base, &page).unwrap();
    flash.read(base, &mut buf[..256]).unwrap();
    defmt::assert_eq!(&buf[..256], &page[..], "page via read");
    defmt::assert_eq!(&flash.mapped()[base as usize..][..256], &page[..], "page via map");

    let big: [u8; 512] = core::array::from_fn(|i| (i as u8).wrapping_mul(7).wrapping_add(3));
    let off = ospi_region(base + 0x480);
    flash.write(off, &big).unwrap();
    flash.read(off, &mut buf[..512]).unwrap();
    defmt::assert_eq!(&buf[..512], &big[..], "page-crossing via read");
    defmt::assert_eq!(
        &flash.mapped()[off as usize..][..512],
        &big[..],
        "page-crossing via map"
    );

    // The prefetch path's 8-byte line buffer (44.3.3.5 note 3) must not keep old data across an
    // erase: the same 8 bytes read uncached (D-cache off) before and after.
    let line = |f: &OspiFlash<'_, Mx25lw51245g>| unsafe { (f.map_addr(off) as *const u64).read_volatile() };
    defmt::assert_eq!(line(&flash), u64::from_le_bytes(big[..8].try_into().unwrap()));
    let (e0, e1) = ospi_range(base, base + 0x1000);
    flash.erase(e0, e1).unwrap();
    defmt::assert_eq!(line(&flash), u64::MAX, "line buffer after erase");
    flash.write(base, &page).unwrap();
    flash.write(off, &big).unwrap();
    let kind = |r: Result<(), embassy_ra::ospi::Error>| r.unwrap_err().kind();
    defmt::assert!(kind(flash.write(base + 8, &page[..16])) == NorFlashErrorKind::NotAligned);
    defmt::assert!(kind(flash.write(base + 0x800, &page[..24])) == NorFlashErrorKind::NotAligned);
    defmt::assert!(kind(flash.erase(base + 0x800, base + 0x1000)) == NorFlashErrorKind::NotAligned);
    defmt::assert!(kind(flash.write(64 << 20, &page[..16])) == NorFlashErrorKind::OutOfBounds);
    defmt::assert!(kind(flash.read(64 << 20, &mut buf[..16])) == NorFlashErrorKind::OutOfBounds);

    // D-cache on: cache the programmed data through the map, erase, and the map shows 0xFF.
    let mut cp = unsafe { cortex_m::Peripherals::steal() };
    cp.SCB.enable_dcache(&mut cp.CPUID);
    let sum: u32 = flash.mapped()[base as usize..][..4096].iter().map(|&x| x as u32).sum();
    defmt::assert_ne!(sum, 0xFF * 4096);
    flash.erase(a, b).unwrap();
    defmt::assert!(
        flash.mapped()[base as usize..][..4096].iter().all(|&x| x == 0xFF),
        "map after erase, D-cache on"
    );
    // And a write with the D-cache on reaches the flash, not the cache.
    flash.write(base, &page).unwrap();
    cp.SCB.clean_invalidate_dcache(&mut cp.CPUID);
    cp.SCB.disable_dcache(&mut cp.CPUID);
    defmt::assert_eq!(
        &flash.mapped()[base as usize..][..256],
        &page[..],
        "D-cache-on write in flash"
    );
    embassy_ra_tests::pass()
}

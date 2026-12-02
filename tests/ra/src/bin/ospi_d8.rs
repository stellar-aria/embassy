#![no_std]
#![no_main]

//! Octal DDR (8D-8D-8D) on the EK-RA8M2's MX25LW51245G: the switch, DS calibration (the passing
//! window and the chosen shift printed), status and erase/program/read round trips in 8D through
//! `read` and the memory map, how data programmed in 1S reads in 8D (printed: the README states
//! it), and back to 1S.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::ospi::flash::{Calibration, Mx25lw51245g, OspiFlash};
use embassy_ra::ospi::{Config, Ospi, Protocol};
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use embassy_ra_tests::{ospi_range, ospi_region};
use embedded_storage::nor_flash::{NorFlash, ReadNorFlash};
use panic_probe as _;

static mut BUF: [u8; 4096] = [0; 4096];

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
    let buf = unsafe { &mut *core::ptr::addr_of_mut!(BUF) };

    // 1S data for the cross-mode check.
    let s1_at = ospi_region(0x03F0_0000);
    let (a, b) = ospi_range(s1_at, s1_at + 0x1000);
    flash.erase(a, b).unwrap();
    let s1_data: [u8; 32] = core::array::from_fn(|i| i as u8);
    flash.write(s1_at, &s1_data).unwrap();

    // OSPI1 (MSTPB17) running: the OCTACLK divider change module-stops both units (9.2.45) and
    // must put OSPI1 back.
    pac::MSTP.mstpcrb().modify(|v| v.0 &= !(1 << 17));
    flash
        .enter_d8(Calibration {
            pattern_offset: ospi_region(0x03FF_F000),
        })
        .unwrap();
    defmt::assert_eq!(pac::MSTP.mstpcrb().read().0 & (1 << 17), 0, "OSPI1 left module-stopped");
    pac::MSTP.mstpcrb().modify(|v| v.0 |= 1 << 17);
    defmt::assert_eq!(flash.protocol(), Protocol::D8);
    defmt::assert_eq!(flash.sclk(), Hertz(83_333_333));
    let pass = pac::OSPI0_B.casttcs(1).read().0;
    let shift = pac::OSPI0_B.wrapcfg().read().0 >> 24 & 0x1F;
    defmt::info!("calibration: pass bitmap {:032b}, DS shift {}", pass, shift);
    defmt::assert!(pass.count_ones() >= 3, "narrow DS window");
    defmt::assert!(!flash.status().unwrap().busy);

    let at = ospi_region(0x03F1_0000);
    let (a, b) = ospi_range(at, at + 0x1000);
    flash.erase(a, b).unwrap();
    flash.read(at, buf).unwrap();
    defmt::assert!(buf.iter().all(|&x| x == 0xFF), "erased in 8D");
    let data: [u8; 4096] = core::array::from_fn(|i| (i as u8) ^ (i >> 8) as u8);
    flash.write(at, &data).unwrap();
    flash.read(at, buf).unwrap();
    defmt::assert_eq!(&buf[..], &data[..], "8D via read");
    defmt::assert_eq!(&flash.mapped()[at as usize..][..4096], &data[..], "8D via map");
    // Odd offsets and lengths (DTR frames start on even addresses, datasheet 8-2 note 5).
    let mut odd = [0u8; 5];
    flash.read(at + 1, &mut odd).unwrap();
    defmt::assert_eq!(odd, data[1..6], "odd offset in 8D");
    defmt::assert_eq!(flash.mapped()[at as usize + 7], data[7], "odd byte via map");

    // Cross-mode: 1S-programmed bytes read in 8D.
    let mut x = [0u8; 32];
    flash.read(s1_at, &mut x).unwrap();
    let swapped: [u8; 32] = core::array::from_fn(|i| s1_data[i ^ 1]);
    let how = if x == s1_data {
        "equal"
    } else if x == swapped {
        "pair-swapped"
    } else {
        "neither"
    };
    defmt::info!("1S data read in 8D: {} ({:x})", how, x[..8]);
    defmt::assert!(how != "neither");

    flash.exit_d8().unwrap();
    defmt::assert_eq!(flash.protocol(), Protocol::S1);
    flash.read(at, buf).unwrap();
    let swapped_back = buf.iter().enumerate().all(|(i, &v)| v == data[i ^ 1]);
    defmt::info!(
        "8D data read in 1S: {}",
        if &buf[..] == &data[..] {
            "equal"
        } else if swapped_back {
            "pair-swapped"
        } else {
            "neither"
        }
    );
    flash.read(s1_at, &mut x).unwrap();
    defmt::assert_eq!(x, s1_data, "1S data in 1S after the round trip");
    embassy_ra_tests::pass()
}

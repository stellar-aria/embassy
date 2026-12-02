#![no_std]
#![no_main]

//! A DS calibration that fails doesn't erase the user's data: the pattern is already in place, so
//! a failing calibration (here provoked by running 8D at 166.7 MHz, above the MX25LW51245G's
//! 133 MHz) returns `Err(Calibration)` with everything else in the pattern's sector intact. (If the
//! part calibrates even there, the switch succeeds; the data must be intact either way.)

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::ospi::flash::{Calibration, Mx25lw51245g, OspiFlash};
use embassy_ra::ospi::{Config, Error, Ospi, Protocol};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use embassy_ra_tests::ospi_region;
use embedded_storage::nor_flash::{NorFlash, ReadNorFlash};
use panic_probe as _;

const CAL: u32 = 0x03FF_F000;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let marker = ospi_region(CAL + 0x100);
    {
        // The pattern in place (a normal switch), and a marker beside it in the same sector.
        let ospi = Ospi::new_with_reset(
            p.OSPI0_B.reborrow(),
            p.P808.reborrow(),
            p.P104.reborrow(),
            p.P100.reborrow(),
            p.P803.reborrow(),
            p.P103.reborrow(),
            p.P101.reborrow(),
            p.P102.reborrow(),
            p.P800.reborrow(),
            p.P802.reborrow(),
            p.P804.reborrow(),
            p.P801.reborrow(),
            p.P106.reborrow(),
            Config::default(),
        );
        let mut f = OspiFlash::new(ospi, Mx25lw51245g).unwrap();
        f.enter_d8(Calibration {
            pattern_offset: ospi_region(CAL),
        })
        .unwrap();
        f.exit_d8().unwrap();
        let mut m = [0u8; 16];
        f.read(marker, &mut m).unwrap();
        if m != [0xA5; 16] {
            defmt::assert!(m.iter().all(|&x| x == 0xFF), "marker slot not blank");
            f.write(marker, &[0xA5; 16]).unwrap();
        }
    }
    let mut config = Config::default();
    config.max_sclk_d8 = Hertz(166_666_667);
    let ospi = Ospi::new_with_reset(
        p.OSPI0_B, p.P808, p.P104, p.P100, p.P803, p.P103, p.P101, p.P102, p.P800, p.P802, p.P804, p.P801, p.P106,
        config,
    );
    let mut f = OspiFlash::new(ospi, Mx25lw51245g).unwrap();
    let r = f.enter_d8(Calibration {
        pattern_offset: ospi_region(CAL),
    });
    defmt::info!("8D at {} Hz: {}", f.sclk().0, r);
    defmt::assert!(r == Ok(()) || r == Err(Error::Calibration));
    if r.is_ok() {
        f.exit_d8().unwrap();
    }
    defmt::assert_eq!(f.protocol(), Protocol::S1);
    let mut m = [0u8; 16];
    f.read(marker, &mut m).unwrap();
    defmt::assert_eq!(m, [0xA5; 16], "the calibration erased the user's data");
    embassy_ra_tests::pass()
}

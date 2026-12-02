#![no_std]
#![no_main]

//! A device left in 8D (the flash dropped in 8D, as after a panic or a debugger reset) is brought back by `OspiFlash::new`,
//! without the reset pin (in-band resets in 8D, then 1S) and with it; a profile for another part
//! gets `WrongId` and sends nothing past the reset and the ID read (the data it could have hit is
//! still there).

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::ospi::flash::{Calibration, Mx25lw51245g, OspiFlash, S28hl512t};
use embassy_ra::ospi::{Config, Error, Ospi};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use embassy_ra_tests::{ospi_range, ospi_region};
use embedded_storage::nor_flash::{NorFlash, ReadNorFlash};
use panic_probe as _;

macro_rules! ospi {
    ($p:ident, reset) => {
        Ospi::new_with_reset(
            $p.OSPI0_B.reborrow(),
            $p.P808.reborrow(),
            $p.P104.reborrow(),
            $p.P100.reborrow(),
            $p.P803.reborrow(),
            $p.P103.reborrow(),
            $p.P101.reborrow(),
            $p.P102.reborrow(),
            $p.P800.reborrow(),
            $p.P802.reborrow(),
            $p.P804.reborrow(),
            $p.P801.reborrow(),
            $p.P106.reborrow(),
            Config::default(),
        )
    };
    ($p:ident) => {
        Ospi::new(
            $p.OSPI0_B.reborrow(),
            $p.P808.reborrow(),
            $p.P104.reborrow(),
            $p.P100.reborrow(),
            $p.P803.reborrow(),
            $p.P103.reborrow(),
            $p.P101.reborrow(),
            $p.P102.reborrow(),
            $p.P800.reborrow(),
            $p.P802.reborrow(),
            $p.P804.reborrow(),
            $p.P801.reborrow(),
            Config::default(),
        )
    };
}

const CAL: u32 = 0x03FF_F000;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let marker = ospi_region(0x03F4_0000);
    {
        let mut f = OspiFlash::new(ospi!(p, reset), Mx25lw51245g).unwrap();
        let (a, b) = ospi_range(marker, marker + 0x1000);
        f.erase(a, b).unwrap();
        f.write(marker, &[0xA5; 16]).unwrap();
        f.enter_d8(Calibration {
            pattern_offset: ospi_region(CAL),
        })
        .unwrap();
        drop(f); // dropping doesn't touch the device: it stays in 8D
    }
    for with_reset in [false, true] {
        let mut f = if with_reset {
            OspiFlash::new(ospi!(p, reset), Mx25lw51245g).unwrap()
        } else {
            OspiFlash::new(ospi!(p), Mx25lw51245g).unwrap()
        };
        let mut m = [0u8; 16];
        f.read(marker, &mut m).unwrap();
        defmt::assert_eq!(m, [0xA5; 16], "recovered (reset pin: {})", with_reset);
        f.enter_d8(Calibration {
            pattern_offset: ospi_region(CAL),
        })
        .unwrap();
        drop(f);
    }
    // The wrong profile, on a part left in 8D, with the reset pin.
    match OspiFlash::new(ospi!(p, reset), S28hl512t) {
        Err(Error::WrongId(id)) => defmt::assert_eq!(id, [0xC2, 0x86, 0x3A]),
        _ => defmt::panic!("expected WrongId"),
    }
    let mut f = OspiFlash::new(ospi!(p, reset), Mx25lw51245g).unwrap();
    let mut m = [0u8; 16];
    f.read(marker, &mut m).unwrap();
    defmt::assert_eq!(m, [0xA5; 16], "untouched by the wrong profile");
    embassy_ra_tests::pass()
}

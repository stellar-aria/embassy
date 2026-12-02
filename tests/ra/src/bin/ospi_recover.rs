#![no_std]
#![no_main]

//! A device left in 8D (the flash dropped in 8D, as after a panic or a debugger reset) is brought back by `OspiFlash::new`,
//! without the reset pin (in-band resets in 8D, then 1S) and with it; a profile for another part
//! gets `WrongId` and sends nothing past the reset and the ID read (the data it could have hit is
//! still there).

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::ospi::flash::{Calibration, Mx25lw51245g, OspiFlash, S28hl512t};
use embassy_ra::ospi::{Command, Config, Error, Ospi, Protocol};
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

const fn s1(cmd: u8, addr: Option<(u32, u8)>) -> Command {
    Command {
        protocol: Protocol::S1,
        cmd: (cmd as u16) << 8,
        addr,
        latency: 0,
    }
}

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
    // exit_d8 with no reset pin (in-band reset from 8D).
    {
        let mut f = OspiFlash::new(ospi!(p), Mx25lw51245g).unwrap();
        f.enter_d8(Calibration {
            pattern_offset: ospi_region(CAL),
        })
        .unwrap();
        f.exit_d8().unwrap();
        let mut m = [0u8; 16];
        f.read(marker, &mut m).unwrap();
        defmt::assert_eq!(m, [0xA5; 16], "1S after an in-band exit_d8");
    }
    // A part reset in the middle of an erase (a debugger reset, a panic) recovers for up to
    // tREADY2 (12 ms for a 4 KB erase, MX Table 15): OspiFlash::new waits it out.
    let victim = ospi_region(0x03F6_0000);
    for with_reset in [true, false] {
        {
            let mut o = ospi!(p);
            o.command(&s1(0x06, None)).unwrap();
            o.command(&s1(0x21, Some((victim, 4)))).unwrap();
        } // dropped mid-erase
        let f = if with_reset {
            OspiFlash::new(ospi!(p, reset), Mx25lw51245g)
        } else {
            OspiFlash::new(ospi!(p), Mx25lw51245g)
        };
        defmt::assert!(f.is_ok(), "new after an interrupted erase (reset pin: {})", with_reset);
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

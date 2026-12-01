#![no_std]
#![no_main]

//! SPI0's pins: routed to the SPI (PSEL 00110b, PMR 1) while it's alive and back to their reset
//! state after; pins from two pin groups are refused (20.6).

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::peripherals::SPI0_B;
use embassy_ra::spi::{self, Config, Spi};
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;

/// PmnPFS without PIDR (bit 1), the read-only input level.
fn pfs(port: usize, pin: usize) -> u32 {
    pac::PFS.pfs(port * 16 + pin).read().0 & !(1 << 1)
}

const PSEL_SPI: u32 = 0b00110 << 24;
const PMR: u32 = 1 << 16;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let before = [pfs(6, 10), pfs(6, 11), pfs(6, 9)];
    {
        let _spi = Spi::new_blocking(
            p.SPI0_B.reborrow(),
            p.P610.reborrow(),
            p.P611.reborrow(),
            p.P609.reborrow(),
            Config::default(),
        );
        for pin in [10, 11, 9] {
            defmt::assert_eq!(pfs(6, pin) & (0x1F << 24 | PMR), PSEL_SPI | PMR, "P6{=usize:02}", pin);
        }
        // Drive capability (DSCR, bits 11:10) as Table 62.63's conditions: high-speed high drive
        // (0b10) for RSPCKA_B, high drive (0b11) for the others.
        defmt::assert_eq!((pfs(6, 10) >> 10) & 3, 0b10, "RSPCKA_B drive");
        defmt::assert_eq!((pfs(6, 11) >> 10) & 3, 0b11, "MOSIA_B drive");
        defmt::assert_eq!((pfs(6, 9) >> 10) & 3, 0b11, "MISOA_B drive");
    }
    defmt::assert_eq!([pfs(6, 10), pfs(6, 11), pfs(6, 9)], before);
    defmt::assert_eq!(before, [0, 0, 0]);

    // RSPCKA_B (P610) with MOSIA_C (P701): two groups.
    let sck = spi::SckPin::<SPI0_B>::group(&*p.P610);
    let mosi = spi::MosiPin::<SPI0_B>::group(&*p.P701);
    defmt::assert_eq!((sck, mosi), (Some('B'), Some('C')));
    let e = spi::__test_check_groups(&[("SCK", sck), ("MOSI", mosi)]).unwrap_err();
    defmt::assert_eq!((e.a, e.b), (("SCK", 'B'), ("MOSI", 'C')));

    // A loopback left on by a dropped driver doesn't carry over to the next one (SPCR2 survives
    // the module stop).
    {
        let mut spi = Spi::new_blocking(
            p.SPI0_B.reborrow(),
            p.P610.reborrow(),
            p.P611.reborrow(),
            p.P609.reborrow(),
            Config::default(),
        );
        spi.__test_loopback(true);
    }
    // The pins are free again.
    let _spi = Spi::new_blocking(p.SPI0_B, p.P610, p.P611, p.P609, Config::default());
    defmt::assert_eq!(pac::SPI0_B.spcr2().read().0, 0, "SPCR2 left over");
    embassy_ra_tests::pass()
}

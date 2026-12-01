#![no_std]
#![no_main]

//! IIC1's pins: routed (PSEL 00111b, PMR 1, pull-up as configured) while held and back to their
//! reset state after; pins from two groups refused (20.6); the bit rate never above the request.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::i2c::{self, Config, I2c};
use embassy_ra::peripherals::IIC1;
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;

/// PmnPFS without PIDR (bit 1), the read-only input level.
fn pfs(port: usize, pin: usize) -> u32 {
    pac::PFS.pfs(port * 16 + pin).read().0 & !(1 << 1)
}

const PSEL_IIC: u32 = 0b00111 << 24;
const PMR: u32 = 1 << 16;
const PCR: u32 = 1 << 4;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let before = [pfs(5, 12), pfs(5, 11)];
    {
        let mut config = Config::default();
        config.pullup = true;
        let i2c = I2c::new_blocking(p.IIC1.reborrow(), p.P512.reborrow(), p.P511.reborrow(), config);
        for pin in [12, 11] {
            defmt::assert_eq!(
                pfs(5, pin) & (0x1F << 24 | PMR | PCR),
                PSEL_IIC | PMR | PCR,
                "P5{=usize}",
                pin
            );
        }
        defmt::assert!(i2c.frequency().0 <= 100_000);
    }
    defmt::assert_eq!([pfs(5, 12), pfs(5, 11)], before);
    {
        let mut config = Config::default();
        config.frequency = Hertz::khz(400);
        let i2c = I2c::new_blocking(p.IIC1.reborrow(), p.P512.reborrow(), p.P511.reborrow(), config);
        defmt::info!("400 kHz asked: {} Hz", i2c.frequency().0);
        defmt::assert!(i2c.frequency().0 <= 400_000 && i2c.frequency().0 > 300_000);
        defmt::assert_eq!(pfs(5, 12) & PCR, 0, "pull-up on without config.pullup");
    }
    // SCL1_A (P512) with SDA1_B (P204): two groups.
    let scl = i2c::SclPin::<IIC1>::group(&*p.P512);
    let sda = i2c::SdaPin::<IIC1>::group(&*p.P204);
    let e = i2c::__test_check_groups(&[("SCL", scl), ("SDA", sda)]).unwrap_err();
    defmt::assert_eq!((e.a, e.b), (("SCL", 'A'), ("SDA", 'B')));
    embassy_ra_tests::pass()
}

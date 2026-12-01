#![no_std]
#![no_main]

//! SPI0 loopback round trips in every mode, both bit orders, and 8-, 16- and 32-bit words.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::rcc;
use embassy_ra::spi::{BitOrder, Config, Spi};
use embassy_ra::time::Hertz;
use embedded_hal_1::spi::{MODE_0, MODE_1, MODE_2, MODE_3};
use panic_probe as _;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut spi = Spi::new_blocking(p.SPI0_B, p.P610, p.P611, p.P609, Config::default());
    spi.__test_loopback(true);
    for mode in [MODE_0, MODE_1, MODE_2, MODE_3] {
        for order in [BitOrder::MsbFirst, BitOrder::LsbFirst] {
            let mut config = Config::default();
            config.frequency = Hertz::mhz(20);
            config.mode = mode;
            config.bit_order = order;
            spi.set_config(&config);

            let tx: [u8; 32] = core::array::from_fn(|i| (i as u8).wrapping_mul(29) ^ 0xA5);
            let mut rx = [0u8; 32];
            spi.blocking_transfer(&mut rx, &tx).unwrap();
            defmt::assert_eq!(rx, tx);

            let tx: [u16; 32] = core::array::from_fn(|i| (i as u16).wrapping_mul(0x1F3D) ^ 0x8001);
            let mut rx = [0u16; 32];
            spi.blocking_transfer(&mut rx, &tx).unwrap();
            defmt::assert_eq!(rx, tx);

            let tx: [u32; 32] = core::array::from_fn(|i| (i as u32).wrapping_mul(0x9E37_79B9) ^ 0x8000_0001);
            let mut rx = [0u32; 32];
            spi.blocking_transfer(&mut rx, &tx).unwrap();
            defmt::assert_eq!(rx, tx);
        }
    }
    embassy_ra_tests::pass()
}

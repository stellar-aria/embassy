#![no_std]
#![no_main]

//! SPI0's bit rate: 1000 bytes at 1 MHz take 8 ms (±5 %, DWT at 1 GHz); the reported rate is never
//! above the request; 31.25 MHz (PCLKA 125 MHz / 4) is exact, and keeps frames back to back.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::rcc;
use embassy_ra::spi::{Config, Spi};
use embassy_ra::time::Hertz;
use panic_probe as _;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();
    let mut config = Config::default();
    config.frequency = Hertz::mhz(1);
    let mut spi = Spi::new_blocking(p.SPI0_B, p.P610, p.P611, p.P609, config);
    spi.__test_loopback(true);
    defmt::assert!(spi.frequency().0 <= 1_000_000);

    let tx = [0x55u8; 1000];
    let mut rx = [0u8; 1000];
    let c0 = embassy_ra_tests::cycles();
    spi.blocking_transfer(&mut rx, &tx).unwrap();
    let ns = embassy_ra_tests::cycles().wrapping_sub(c0);
    defmt::info!("1000 bytes at {} Hz: {=u32} ns", spi.frequency().0, ns);
    let want = 8_000u64 * 1_000_000_000 / spi.frequency().0 as u64;
    defmt::assert!(
        (ns as u64) * 100 >= want * 95 && (ns as u64) * 100 <= want * 105,
        "{} ns, want {} ns",
        ns,
        want
    );
    defmt::assert_eq!(rx, tx);

    config.frequency = Hertz(31_250_000);
    spi.set_config(&config);
    defmt::assert_eq!(spi.frequency(), Hertz(31_250_000));
    // Back-to-back frames at speed: no overrun, and within 10 % of 8 bits per byte.
    let tx: [u8; 1000] = core::array::from_fn(|i| (i * 13) as u8);
    let c0 = embassy_ra_tests::cycles();
    spi.blocking_transfer(&mut rx, &tx).unwrap();
    let ns = embassy_ra_tests::cycles().wrapping_sub(c0);
    defmt::info!("1000 bytes at 31.25 MHz: {=u32} ns", ns);
    defmt::assert_eq!(rx, tx);
    defmt::assert!(ns <= 256_000 * 110 / 100, "{} ns", ns);
    config.frequency = Hertz::mhz(7);
    spi.set_config(&config);
    defmt::assert!(spi.frequency().0 <= 7_000_000);
    embassy_ra_tests::pass()
}

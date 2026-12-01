#![no_std]
#![no_main]

//! SPI0 blocking transfers in loopback (SPCR2.SPLP2: received data = transmitted data): lengths
//! around the 4-stage FIFO, a long transfer, mismatched read/write lengths (embedded-hal: extra
//! reads are filled from 0x00 writes, extra writes are discarded), and in place.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::rcc;
use embassy_ra::spi::{Config, Spi};
use embassy_ra::time::Hertz;
use panic_probe as _;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut config = Config::default();
    config.frequency = Hertz::mhz(10);
    let mut p = p;
    // Transmit only (no MISO pin) and receive only (no MOSI pin; 0 words are sent).
    {
        let mut spi = Spi::new_blocking_txonly(p.SPI0_B.reborrow(), p.P610.reborrow(), p.P611.reborrow(), config);
        spi.blocking_write(&[1u8, 2, 3, 4, 5]).unwrap();
    }
    {
        let mut spi = Spi::new_blocking_rxonly(p.SPI0_B.reborrow(), p.P610.reborrow(), p.P609.reborrow(), config);
        spi.__test_loopback(true);
        let mut rx = [0xEEu8; 7];
        spi.blocking_read(&mut rx).unwrap();
        defmt::assert_eq!(rx, [0u8; 7]);
    }
    let mut spi = Spi::new_blocking(p.SPI0_B, p.P610, p.P611, p.P609, config);
    spi.__test_loopback(true);

    let src: [u8; 300] = core::array::from_fn(|i| (i * 37 + 11) as u8);
    for n in [1, 3, 4, 5, 300] {
        let mut rx = [0u8; 300];
        spi.blocking_transfer(&mut rx[..n], &src[..n]).unwrap();
        defmt::assert_eq!(rx[..n], src[..n], "length {}", n);
    }

    // Read longer than write: the rest are reads of 0x00 writes.
    let mut rx = [0xEEu8; 10];
    spi.blocking_transfer(&mut rx, &src[..4]).unwrap();
    defmt::assert_eq!(rx[..4], src[..4]);
    defmt::assert_eq!(rx[4..], [0u8; 6]);

    // Write longer than read: all written, the rest of the reads discarded.
    let mut rx = [0u8; 4];
    spi.blocking_transfer(&mut rx, &src[..10]).unwrap();
    defmt::assert_eq!(rx, src[..4]);
    // Nothing left over: the next transfer reads its own data.
    let mut rx = [0u8; 2];
    spi.blocking_transfer(&mut rx, &[0x5A, 0xC3]).unwrap();
    defmt::assert_eq!(rx, [0x5A, 0xC3]);

    let mut buf: [u8; 64] = core::array::from_fn(|i| 255 - i as u8);
    let want = buf;
    spi.blocking_transfer_in_place(&mut buf).unwrap();
    defmt::assert_eq!(buf, want);

    // write and read alone.
    spi.blocking_write(&src[..17]).unwrap();
    let mut rx = [0xEEu8; 9];
    spi.blocking_read(&mut rx).unwrap();
    defmt::assert_eq!(rx, [0u8; 9]);

    // embedded-hal's SpiBus.
    use embedded_hal_1::spi::SpiBus;
    let mut rx = [0u8; 5];
    SpiBus::transfer(&mut spi, &mut rx, &src[..5]).unwrap();
    defmt::assert_eq!(rx, src[..5]);
    SpiBus::<u8>::flush(&mut spi).unwrap();
    embassy_ra_tests::pass()
}

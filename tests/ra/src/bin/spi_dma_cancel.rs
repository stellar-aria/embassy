#![no_std]
#![no_main]

//! An SPI0 DMA transfer dropped part way (65 535 bytes at 1 MHz, dropped after 1 ms) leaves both
//! DMA channels stopped and the SPI disabled, and the next transfer is correct.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::dma::{self, Dma};
use embassy_ra::spi::{Config, Spi};
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use embassy_time::{Duration, with_timeout};
use panic_probe as _;

embassy_ra::bind_interrupts!(struct TxIrq {
    IEL8 => dma::InterruptHandler;
});
embassy_ra::bind_interrupts!(struct RxIrq {
    IEL9 => dma::InterruptHandler;
});

static mut TX: [u8; 65_535] = [0xA5; 65_535];
static mut RX: [u8; 65_535] = [0; 65_535];

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut config = Config::default();
    config.frequency = Hertz::mhz(1);
    let tx_dma = Dma::new(p.DMAC00, TxIrq);
    let rx_dma = Dma::new(p.DMAC01, RxIrq);
    let mut spi = Spi::new(p.SPI0_B, p.P610, p.P611, p.P609, tx_dma, rx_dma, config);
    spi.__test_loopback(true);
    // Safety: the only users of these statics.
    let (tx, rx) = unsafe { (&*core::ptr::addr_of!(TX), &mut *core::ptr::addr_of_mut!(RX)) };

    let r = with_timeout(Duration::from_millis(1), spi.transfer(&mut rx[..], &tx[..])).await;
    defmt::assert!(r.is_err(), "a 65 535-byte transfer at 1 MHz finished within 1 ms");
    for ch in [pac::DMAC00, pac::DMAC01] {
        defmt::assert_eq!(ch.dmcnt().read().0 & 1, 0, "DMA channel still enabled");
        defmt::assert_eq!(ch.dmsts().read().0 & (1 << 7), 0, "DMA channel still active");
    }
    defmt::assert_eq!(pac::SPI0_B.spcr().read().0 & 1, 0, "SPI still enabled");
    let got = rx.iter().take_while(|x| **x == 0xA5).count();
    defmt::info!("{} bytes before the drop", got);
    defmt::assert!(got > 50 && got < 200, "{} bytes in 1 ms at 1 MHz", got);

    let src: [u8; 16] = core::array::from_fn(|i| i as u8 * 17);
    let mut dst = [0u8; 16];
    spi.transfer(&mut dst, &src).await.unwrap();
    defmt::assert_eq!(dst, src);
    embassy_ra_tests::pass()
}

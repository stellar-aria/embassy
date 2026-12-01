#![no_std]
#![no_main]

//! A writer that stops feeding the TX ring gets one Underrun, then streams on cleanly; a reader
//! that stops draining the RX ring gets one Overrun, then reads on cleanly.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::dma::{self, Dma};
use embassy_ra::rcc;
use embassy_ra::ssie::{Config, Error, Ssie};
use embassy_ra::time::Hertz;
use embassy_time::Timer;
use panic_probe as _;

embassy_ra::bind_interrupts!(struct TxIrq {
    IEL8 => dma::InterruptHandler;
});
embassy_ra::bind_interrupts!(struct RxIrq {
    IEL9 => dma::InterruptHandler;
});

#[repr(C, align(32))]
struct Rings {
    tx: [u32; 512],
    rx: [u32; 512],
}
static mut RINGS: Rings = Rings {
    tx: [0; 512],
    rx: [0; 512],
};

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let r = unsafe { &mut *core::ptr::addr_of_mut!(RINGS) };
    let mut config = Config::default();
    config.rx_pullup = true;
    let mut ssie = Ssie::new(
        p.SSIE0,
        p.GPT322,
        p.P112,
        p.P113,
        p.P115,
        p.P114,
        Dma::new(p.DMAC00, TxIrq),
        Dma::new(p.DMAC01, RxIrq),
        &mut r.tx,
        &mut r.rx,
        config,
    );
    let chunk = [0x1234_5678u32; 64];
    let mut rx = [0u32; 64];
    // 50 ms of words, 64 at a time.
    let per_50ms = (ssie.sample_rate().0 / 10) as usize / 64;

    for _ in 0..per_50ms / 5 {
        ssie.write(&chunk).await.unwrap();
    }
    Timer::after_millis(20).await;
    defmt::assert_eq!(ssie.write(&chunk).await, Err(Error::Underrun));
    for i in 0..per_50ms {
        let r = ssie.write(&chunk).await;
        defmt::assert!(r.is_ok(), "write {} after the underrun: {}", i, r);
    }

    for _ in 0..per_50ms / 5 {
        ssie.read(&mut rx).await.unwrap();
    }
    Timer::after_millis(20).await;
    defmt::assert_eq!(ssie.read(&mut rx).await, Err(Error::Overrun));
    for i in 0..per_50ms {
        let r = ssie.read(&mut rx).await;
        defmt::assert!(r.is_ok(), "read {} after the overrun: {}", i, r);
    }
    embassy_ra_tests::pass()
}

#![no_std]
#![no_main]

//! A writer that stops feeding the TX ring gets one Underrun, then streams on cleanly; a reader
//! that stops draining the RX ring gets one Overrun, then reads on cleanly.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::poll_once;
use embassy_ra::dma::{self, Dma};
use embassy_ra::ssie::{Config, Error, Ssie};
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use embassy_time::Timer;
use panic_probe as _;

embassy_ra::bind_interrupts!(struct TxIrq {
    IEL8 => dma::InterruptHandler;
});
embassy_ra::bind_interrupts!(struct RxIrq {
    IEL9 => dma::InterruptHandler;
});

#[repr(C, align(2048))]
struct Rings {
    tx: [u32; 512],
    rx: [u32; 512],
}
static mut RINGS: Rings = Rings {
    tx: [0; 512],
    rx: [0; 512],
};

#[embassy_executor::task]
async fn stop_tx_dma() {
    Timer::after_millis(1).await;
    pac::DMAC00.dmcnt().write_value(pac::dmac::regs::Dmcnt(0));
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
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
    // A real FIFO underflow: the TX DMA stalls (stopped here by hand) and the FIFO runs dry. SSIE
    // then sends zeros until restarted (46.6.6): the next write reports it, restarts SSIE and the
    // DMA, and the stream goes on with no error left behind. (The writer sat idle through the
    // reads above: its first write reports that.)
    let _ = ssie.write(&chunk).await;
    for _ in 0..per_50ms / 5 {
        ssie.write(&chunk).await.unwrap();
    }
    pac::DMAC00.dmcnt().write_value(pac::dmac::regs::Dmcnt(0));
    Timer::after_millis(2).await;
    defmt::assert_ne!(ssie.__test_ssisr() & 1 << 29, 0, "no TX underflow");
    defmt::assert_eq!(ssie.write(&chunk).await, Err(Error::Underrun));
    {
        let (mut w, mut r) = ssie.split();
        let writer = async {
            for i in 0..per_50ms {
                let res = w.write(&chunk).await;
                defmt::assert!(res.is_ok(), "write {} after the restart: {}", i, res);
            }
        };
        let reader = async {
            // The reader saw the restart's gap: one Overrun, then clean reads.
            defmt::assert_eq!(r.read(&mut rx).await, Err(Error::Overrun));
            for i in 0..per_50ms {
                let res = r.read(&mut rx).await;
                defmt::assert!(res.is_ok(), "read {} after the restart: {}", i, res);
            }
        };
        embassy_futures::join::join(writer, reader).await;
    }

    // The TX DMA stops while a write waits for room: the write is woken (by the RX channel's
    // interrupts) and reports it instead of waiting forever; then the stream goes on.
    let big = [0u32; 1024];
    // (The writer sat idle through the reads above: resynchronise first.) The stopper runs in
    // another task: a join would poll the write whenever the stopper woke.
    let _ = ssie.write(&chunk).await;
    // This task read before, so its waker is the RX channel's: leave a no-op one there instead,
    // as when the reader is another task (reads polled once until one pends past the backlog).
    defmt::assert!((0..32).any(|_| poll_once(ssie.read(&mut rx)).is_pending()));
    spawner.spawn(stop_tx_dma().unwrap());
    let res = ssie.write(&big).await;
    defmt::assert_eq!(res, Err(Error::Underrun));
    for i in 0..per_50ms {
        let res = ssie.write(&chunk).await;
        defmt::assert!(res.is_ok(), "write {} after the stopped DMA: {}", i, res);
    }
    defmt::assert_eq!(ssie.__test_ssisr() & (1 << 29 | 1 << 26), 0, "error flags left set");
    defmt::assert_eq!(pac::DMAC00.dmcnt().read().0 & 1, 1, "TX DMA not running");
    embassy_ra_tests::pass()
}

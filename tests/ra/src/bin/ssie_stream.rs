#![no_std]
#![no_main]

//! SSIE0 streaming through the DMA rings: 200 ms of writes take 200 ms at the sample rate, with a
//! neighbour task holding the executor for 1 ms at a time; reads of the unconnected, pulled-up
//! RXD are all ones; a dropped stream leaves nothing running; the same holds with the M85 D-cache
//! on, and for 16-bit data through u16 rings.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::poll_once;
use embassy_ra::dma::{self, Dma};
use embassy_ra::ssie::{Config, DataBits, Sample, Ssie};
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;

embassy_ra::bind_interrupts!(struct TxIrq {
    IEL8 => dma::InterruptHandler;
});
embassy_ra::bind_interrupts!(struct RxIrq {
    IEL9 => dma::InterruptHandler;
});

const RING: usize = 512;
#[repr(C, align(2048))]
struct Rings {
    tx: [u32; RING],
    rx: [u32; RING],
}
static mut RINGS: Rings = Rings {
    tx: [0; RING],
    rx: [0; RING],
};
#[repr(C, align(1024))]
struct Rings16 {
    tx: [u16; RING],
    rx: [u16; RING],
}
static mut RINGS16: Rings16 = Rings16 {
    tx: [0; RING],
    rx: [0; RING],
};

macro_rules! ssie {
    ($p:ident, $rings:ident, $bits:expr) => {{
        // Safety: the only user of the rings, one Ssie at a time.
        let r = unsafe { &mut *core::ptr::addr_of_mut!($rings) };
        let mut config = Config::default();
        config.rx_pullup = true;
        config.data_bits = $bits;
        Ssie::new(
            $p.SSIE0.reborrow(),
            $p.GPT322.reborrow(),
            $p.P112.reborrow(),
            $p.P113.reborrow(),
            $p.P115.reborrow(),
            $p.P114.reborrow(),
            Dma::new($p.DMAC00.reborrow(), TxIrq),
            Dma::new($p.DMAC01.reborrow(), RxIrq),
            &mut r.tx,
            &mut r.rx,
            config,
        )
    }};
}

/// Stream `ms` milliseconds of a ramp (`make`) out and the same amount in, 64 samples at a time,
/// the two directions in parallel, beside a neighbour task that holds the executor for 1 ms every
/// 2.5 ms (the ring, 5.4 ms, carries the stream across it). Returns the ns the writes took after
/// the first ring-full (which goes out at once) and the samples that covers. Every sample read
/// must be `ones`.
async fn stream<W: Sample + PartialEq + defmt::Format>(
    ssie: &mut Ssie<'_, W>,
    ms: u32,
    make: fn(u32) -> W,
    ones: W,
) -> (u32, u32) {
    let words = (2 * ssie.sample_rate().0 as u64 * ms as u64 / 1000) as u32 / 64 * 64;
    let (mut w, mut r) = ssie.split();
    let writer = async {
        let mut chunk = [W::default(); 64];
        let mut c0 = 0;
        let mut n = 0u32;
        while n < words {
            for (i, x) in chunk.iter_mut().enumerate() {
                *x = make(n.wrapping_add(i as u32));
            }
            w.write(&chunk).await.unwrap();
            n += 64;
            if n as usize == RING {
                c0 = embassy_ra_tests::cycles();
            }
        }
        embassy_ra_tests::cycles().wrapping_sub(c0)
    };
    let reader = async {
        let mut rx = [W::default(); 64];
        let mut n = 0u32;
        while n < words {
            r.read(&mut rx).await.unwrap();
            defmt::assert!(rx.iter().all(|x| *x == ones), "RX sample not all ones: {}", rx[..4]);
            n += 64;
        }
    };
    let done = core::cell::Cell::new(false);
    let both = async {
        let r = embassy_futures::join::join(writer, reader).await;
        done.set(true);
        r
    };
    let neighbour = async {
        while !done.get() {
            embassy_time::Timer::after_micros(2500).await;
            let c0 = embassy_ra_tests::cycles();
            while embassy_ra_tests::cycles().wrapping_sub(c0) < 1_000_000 {}
        }
    };
    let ((ns, ()), ()) = embassy_futures::join::join(both, neighbour).await;
    (ns, words - RING as u32)
}

/// The writes took the stream's time: the rate within 1 %, plus up to half a ring for the last
/// refill (room comes at each half-ring interrupt).
fn check_timing(what: &str, fs: u64, ns: u32, timed: u32) {
    let want = timed as u64 * 1_000_000_000 / (2 * fs);
    let half_ns = (RING / 2) as u64 * 1_000_000_000 / (2 * fs);
    defmt::info!(
        "{}: {} samples in {=u32} ns (want {} ns + up to {} ns)",
        what,
        timed,
        ns,
        want,
        half_ns
    );
    defmt::assert!(
        ns as u64 * 100 >= want * 99 && ns as u64 * 100 <= (want + half_ns) * 101,
        "{} ns vs {} ns",
        ns,
        want
    );
}

fn no_dma_running() {
    for ch in [pac::DMAC00, pac::DMAC01] {
        defmt::assert_eq!(ch.dmcnt().read().0 & 1, 0, "DMA left running");
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();
    let ramp32: fn(u32) -> u32 = |n| n.wrapping_mul(0x0101_0101);
    for dcache in [false, true] {
        if dcache {
            let mut cp = unsafe { cortex_m::Peripherals::steal() };
            cp.SCB.enable_dcache(&mut cp.CPUID);
        }
        let mut ssie = ssie!(p, RINGS, DataBits::B32);
        let fs = ssie.sample_rate().0 as u64;
        let (ns, timed) = stream(&mut ssie, 200, ramp32, 0xFFFF_FFFF).await;
        check_timing(if dcache { "32-bit, D-cache on" } else { "32-bit" }, fs, ns, timed);

        // Dropped mid-stream: a write waiting for room, then the Ssie. (The pause since the stream
        // ended is an underrun; the first write resynchronises.)
        let _ = ssie.write(&[0; 8]).await;
        {
            let big = [0u32; 4 * RING];
            let mut f = core::pin::pin!(ssie.write(&big));
            defmt::assert!(poll_once(f.as_mut()).is_pending());
        }
        drop(ssie);
        no_dma_running();
        let mut ssie = ssie!(p, RINGS, DataBits::B32);
        stream(&mut ssie, 50, ramp32, 0xFFFF_FFFF).await;
    }

    // 16-bit data: halfword FIFO accesses through u16 rings.
    let mut ssie = ssie!(p, RINGS16, DataBits::B16);
    let fs = ssie.sample_rate().0 as u64;
    let (ns, timed) = stream(&mut ssie, 200, |n| n as u16, 0xFFFF).await;
    check_timing("16-bit", fs, ns, timed);
    drop(ssie);
    no_dma_running();
    embassy_ra_tests::pass()
}

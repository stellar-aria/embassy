#![no_std]
#![no_main]

//! SSIE0 streaming through the DMA rings: 200 ms of writes take 200 ms at the sample rate, reads
//! of the unconnected, pulled-up RXD are all ones, a dropped stream leaves nothing running, and
//! the same holds with the M85 D-cache on.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::poll_once;
use embassy_ra::dma::{self, Dma};
use embassy_ra::ssie::{Config, Ssie};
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
#[repr(C, align(32))]
struct Rings {
    tx: [u32; RING],
    rx: [u32; RING],
}
static mut RINGS: Rings = Rings {
    tx: [0; RING],
    rx: [0; RING],
};

macro_rules! ssie {
    ($p:ident) => {{
        // Safety: the only user of RINGS, one Ssie at a time.
        let r = unsafe { &mut *core::ptr::addr_of_mut!(RINGS) };
        let mut config = Config::default();
        config.rx_pullup = true;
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

/// Stream `ms` milliseconds of a ramp out and the same amount in, 64 words at a time, the two
/// directions in parallel; returns the ns the writes took after the first ring-full (which goes
/// out at once) and how many words that covers. Checks every word read.
async fn stream(ssie: &mut Ssie<'_>, ms: u32) -> (u32, u32) {
    let words = (2 * ssie.sample_rate().0 as u64 * ms as u64 / 1000) as u32 / 64 * 64;
    let (mut w, mut r) = ssie.split();
    let writer = async {
        let mut chunk = [0u32; 64];
        let mut c0 = 0;
        let mut n = 0u32;
        while n < words {
            for (i, x) in chunk.iter_mut().enumerate() {
                *x = n.wrapping_add(i as u32).wrapping_mul(0x0101_0101);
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
        let mut rx = [0u32; 64];
        let mut n = 0u32;
        while n < words {
            r.read(&mut rx).await.unwrap();
            defmt::assert!(
                rx.iter().all(|x| *x == 0xFFFF_FFFF),
                "RX word not all ones: {:x}",
                rx[..4]
            );
            n += 64;
        }
    };
    let (ns, ()) = embassy_futures::join::join(writer, reader).await;
    (ns, words - RING as u32)
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();
    for dcache in [false, true] {
        if dcache {
            let mut cp = unsafe { cortex_m::Peripherals::steal() };
            cp.SCB.enable_dcache(&mut cp.CPUID);
        }
        let mut ssie = ssie!(p);
        let fs = ssie.sample_rate().0 as u64;
        let (ns, timed) = stream(&mut ssie, 200).await;
        let want = timed as u64 * 1_000_000_000 / (2 * fs);
        // A full ring is refilled when the DMA wraps, so the last write can finish up to one ring
        // late: the rate within 1 %, plus that.
        let ring_ns = RING as u64 * 1_000_000_000 / (2 * fs);
        defmt::info!(
            "D-cache {}: {} words in {=u32} ns (want {} ns + up to {} ns)",
            dcache,
            timed,
            ns,
            want,
            ring_ns
        );
        defmt::assert!(
            ns as u64 * 100 >= want * 99 && ns as u64 * 100 <= (want + ring_ns) * 101,
            "{} ns vs {} ns",
            ns,
            want
        );

        // Dropped mid-stream: a write waiting for room, then the Ssie. (The pause since the stream
        // ended is an underrun; the first write resynchronises.)
        let _ = ssie.write(&[0; 8]).await;
        {
            let big = [0u32; 4 * RING];
            let mut f = core::pin::pin!(ssie.write(&big));
            defmt::assert!(poll_once(f.as_mut()).is_pending());
        }
        drop(ssie);
        for ch in [pac::DMAC00, pac::DMAC01] {
            defmt::assert_eq!(ch.dmcnt().read().0 & 1, 0, "DMA left running");
        }
        let mut ssie = ssie!(p);
        stream(&mut ssie, 50).await;
    }
    embassy_ra_tests::pass()
}

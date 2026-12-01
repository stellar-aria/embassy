#![no_std]
#![no_main]

//! SSIE0 as I²S/TDM master on the GPT audio clock: the LR clock measured on its pin (P113, read
//! through PmnPFS.PIDR against DWT) runs at the reported sample rate; streaming silence through the
//! DMA ring raises no FIFO underflow.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::dma::{self, Dma};
use embassy_ra::ssie::{Config, DataBits, Format, Ssie};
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

#[repr(C, align(32))]
struct Rings {
    tx: [u32; 512],
    rx: [u32; 512],
}
static mut RINGS: Rings = Rings {
    tx: [0; 512],
    rx: [0; 512],
};

/// Rising edges of P113 over `ms` milliseconds, as a frequency.
fn lrck_hz(ms: u32) -> u32 {
    let level = || pac::PFS.pfs(16 + 13).read().0 & (1 << 1) != 0;
    let (mut prev, mut edges) = (level(), 0u32);
    let c0 = embassy_ra_tests::cycles();
    while embassy_ra_tests::cycles().wrapping_sub(c0) < ms * 1_000_000 {
        let l = level();
        if l && !prev {
            edges += 1;
        }
        prev = l;
    }
    edges * 1000 / ms
}

fn ppm(a: u32, b: u32) -> u64 {
    (a as i64 - b as i64).unsigned_abs() * 1_000_000 / b as u64
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();
    let mut configs = [Config::default(); 3];
    configs[1].data_bits = DataBits::B16;
    configs[2].format = Format::Tdm { channels: 8 };
    for config in configs {
        // Safety: the only user of RINGS, one Ssie at a time.
        let r = unsafe { &mut *core::ptr::addr_of_mut!(RINGS) };
        let ssie = Ssie::new(
            p.SSIE0.reborrow(),
            p.GPT322.reborrow(),
            p.P112.reborrow(),
            p.P113.reborrow(),
            p.P115.reborrow(),
            p.P114.reborrow(),
            Dma::new(p.DMAC00.reborrow(), TxIrq),
            Dma::new(p.DMAC01.reborrow(), RxIrq),
            &mut r.tx,
            &mut r.rx,
            config,
        );
        Timer::after_millis(5).await;
        let f = lrck_hz(20);
        let fs = ssie.sample_rate().0;
        defmt::info!(
            "{} {}: sample rate {} Hz, LRCK measured {} Hz",
            config.format,
            config.data_bits,
            fs,
            f
        );
        defmt::assert!(ppm(fs, 48_000) < 20_000, "sample rate {} Hz", fs);
        defmt::assert!(ppm(f, fs) < 5_000, "LRCK {} Hz vs {} Hz", f, fs);
        Timer::after_millis(50).await;
        let sr = ssie.__test_ssisr();
        defmt::assert_eq!(sr & (1 << 29), 0, "TX underflow: SSISR {:x}", sr);
    }
    embassy_ra_tests::pass()
}

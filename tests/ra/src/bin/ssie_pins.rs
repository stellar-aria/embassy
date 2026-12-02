#![no_std]
#![no_main]

//! SSIE0's pins routed (PSEL 0b10010, PMR 1; RXD's pull-up as configured) while it runs; after
//! drop: pins at reset, SSIE0 and GPT2 module-stopped, both DMA channels stopped. Pins from two
//! groups are refused (20.6).

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::dma::{self, Dma};
use embassy_ra::ssie::{self, Config, Ssie};
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;

embassy_ra::bind_interrupts!(struct TxIrq {
    IEL8 => dma::InterruptHandler;
});
embassy_ra::bind_interrupts!(struct RxIrq {
    IEL9 => dma::InterruptHandler;
});

#[repr(C, align(1024))]
struct Rings {
    tx: [u32; 256],
    rx: [u32; 256],
}
static mut RINGS: Rings = Rings {
    tx: [0; 256],
    rx: [0; 256],
};

/// PmnPFS without PIDR (bit 1).
fn pfs(port: usize, pin: usize) -> u32 {
    pac::PFS.pfs(port * 16 + pin).read().0 & !(1 << 1)
}

const PSEL_SSIE: u32 = 0b10010 << 24;
const PMR: u32 = 1 << 16;
const PCR: u32 = 1 << 4;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let before = [pfs(1, 12), pfs(1, 13), pfs(1, 14), pfs(1, 15)];
    {
        let r = unsafe { &mut *core::ptr::addr_of_mut!(RINGS) };
        let mut config = Config::default();
        config.rx_pullup = true;
        let _ssie = Ssie::new(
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
        for pin in 12..=15 {
            defmt::assert_eq!(pfs(1, pin) & (0x1F << 24 | PMR), PSEL_SSIE | PMR, "P1{=usize}", pin);
        }
        defmt::assert_eq!(pfs(1, 14) & PCR, PCR, "RXD pull-up");
        defmt::assert_eq!(pfs(1, 15) & PCR, 0, "pull-up on TXD");
        // The outputs at high drive, which the SSIE AC timing assumes (Table 62.74 note 1).
        for pin in [12, 13, 15] {
            defmt::assert_eq!(pfs(1, pin) >> 10 & 0b11, 0b11, "P1{=usize} drive", pin);
        }
    }
    defmt::assert_eq!([pfs(1, 12), pfs(1, 13), pfs(1, 14), pfs(1, 15)], before);
    defmt::assert_ne!(pac::MSTP.mstpcrc().read().0 & (1 << 8), 0, "SSIE0 still running");
    defmt::assert_ne!(pac::MSTP.mstpcre().read().0 & (1 << 29), 0, "GPT2 still running");
    for ch in [pac::DMAC00, pac::DMAC01] {
        defmt::assert_eq!(ch.dmcnt().read().0 & 1, 0, "DMA channel still enabled");
    }
    // SSIBCK0_A (P403) with SSITXD0_B (P115): two groups.
    let a = ssie::BckPin::group(&*p.P403);
    let b = ssie::TxdPin::group(&*p.P115);
    let e = ssie::__test_check_groups(&[("BCK", a), ("TXD", b)]).unwrap_err();
    defmt::assert_eq!((e.a, e.b), (("BCK", 'A'), ("TXD", 'B')));
    embassy_ra_tests::pass()
}

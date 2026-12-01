#![no_std]
#![no_main]

//! DMA to and from the M85's DTCM (0x2000_0000, 128 KB): the DMAC only reaches the TCMs through
//! their system-bus alias, so the HAL must translate the CPU address.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::dma::{self, Dma};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use embassy_time::{Duration, with_timeout};
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL8 => dma::InterruptHandler;
});

/// 1 KB of DTCM well below the stack tests that use its top.
const DTCM_BUF: usize = 0x2001_0000;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut dma = Dma::new(p.DMAC00, Irqs);
    // Safety: unused DTCM, written before it is read (the TCM isn't ECC-initialized).
    let tcm = unsafe { core::slice::from_raw_parts_mut(DTCM_BUF as *mut u32, 256) };
    for (i, w) in tcm.iter_mut().enumerate() {
        *w = 0xD7C0_0000 | i as u32;
    }

    let mut sram = [0u32; 256];
    let r = with_timeout(Duration::from_millis(10), dma.memcpy(tcm, &mut sram)).await;
    defmt::assert!(r.is_ok(), "DTCM -> SRAM never completed");
    defmt::assert!(sram[..] == tcm[..], "DTCM -> SRAM copy differs");

    let back: [u32; 256] = core::array::from_fn(|i| 0x5A5A_0000 ^ i as u32);
    let r = with_timeout(Duration::from_millis(10), dma.memcpy(&back, tcm)).await;
    defmt::assert!(r.is_ok(), "SRAM -> DTCM never completed");
    defmt::assert!(back[..] == tcm[..], "SRAM -> DTCM copy differs");
    embassy_ra_tests::pass()
}

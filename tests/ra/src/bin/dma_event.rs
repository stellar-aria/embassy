#![no_std]
#![no_main]

//! An event-paced DMA read: GPT322 overflows every 1 µs and each overflow moves one GTCNT sample.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::dma::{self, Dma};
use embassy_ra::icu::Event;
use embassy_ra::shared::{MstpReg, modify_mstp};
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL8 => dma::InterruptHandler;
});

/// GPT2_OVF (User's Manual Table 14.5).
const GPT2_OVF: Event = Event(0x199);

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();
    let mut dma = Dma::new(p.DMAC00, Irqs);

    // GPT322: up-counting, GTCLK (PCLKD 250 MHz) / 1, period 250 counts = 1 µs.
    modify_mstp(MstpReg::E, |v| v & !(1 << 29));
    let g = pac::GPT322;
    g.gtwp().write_value(pac::gpt32::regs::Gtwp(0xA500));
    g.gtcr().write_value(pac::gpt32::regs::Gtcr(0));
    g.gtuddtyc().write_value(pac::gpt32::regs::Gtuddtyc(0b11));
    g.gtpr().write_value(pac::gpt32::regs::Gtpr(249));
    g.gtcnt().write_value(pac::gpt32::regs::Gtcnt(0));
    g.gtcr().write_value(pac::gpt32::regs::Gtcr(1));

    let mut buf = [0xFFFF_FFFFu32; 16];
    let c0 = embassy_ra_tests::cycles();
    // Safety: GTCNT is a 32-bit register for the whole transfer.
    unsafe { dma.read(GPT2_OVF, g.gtcnt().as_ptr() as *const u32, &mut buf) }.await;
    let us = embassy_ra_tests::cycles().wrapping_sub(c0) / 1000;
    g.gtcr().write_value(pac::gpt32::regs::Gtcr(0));

    defmt::info!("16 event-paced samples in {=u32} us: {}", us, buf);
    defmt::assert!(buf.iter().all(|&s| s < 250));
    // 16 one-per-overflow transfers can't finish in under 15 periods; the measurement also
    // includes the channel setup and the completion interrupt and wake.
    defmt::assert!((15..=25).contains(&us));
    embassy_ra_tests::pass()
}

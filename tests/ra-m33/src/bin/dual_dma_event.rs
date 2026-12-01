#![no_std]
#![no_main]

//! M33 half of dual_dma_event: an event-paced DMA read on DMAC1, triggered by GPT322's overflow.

use embassy_executor::Spawner;
use embassy_ra::dma::{self, Dma};
use embassy_ra::icu::Event;
use embassy_ra::pac;
use embassy_ra::shared::{MstpReg, modify_mstp};
use embassy_ra_tests_m33 as _;
use embassy_time::{Duration, with_timeout};
use ra_test_mailbox::mailbox;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL8 => dma::InterruptHandler;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_secondary();
    let m = mailbox();
    let mut dma = Dma::new(p.DMAC00, Irqs);
    modify_mstp(MstpReg::E, |v| v & !(1 << 29));
    let g = pac::GPT322;
    g.gtwp().write_value(pac::gpt32::regs::Gtwp(0xA500));
    g.gtcr().write_value(pac::gpt32::regs::Gtcr(0));
    g.gtuddtyc().write_value(pac::gpt32::regs::Gtuddtyc(0b11));
    g.gtpr().write_value(pac::gpt32::regs::Gtpr(249));
    g.gtcnt().write_value(pac::gpt32::regs::Gtcnt(0));
    g.gtcr().write_value(pac::gpt32::regs::Gtcr(1));

    let mut buf = [0xFFFF_FFFFu32; 16];
    let r = with_timeout(Duration::from_millis(10), unsafe {
        dma.read(Event(0x199), g.gtcnt().as_ptr() as *const u32, &mut buf)
    })
    .await;
    g.gtcr().write_value(pac::gpt32::regs::Gtcr(0));
    m.set_value(0, r.is_ok() as u32);
    m.set_value(1, buf.iter().all(|&s| s < 250) as u32);
    m.set_stage(1);
    loop {
        embassy_time::Timer::after_secs(1).await;
    }
}

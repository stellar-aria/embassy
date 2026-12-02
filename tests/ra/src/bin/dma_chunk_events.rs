#![no_std]
#![no_main]

//! The longest event-paced read (65 535 units, one transfer count) drops no event. Longer ones are
//! refused (host test `event_paced_len_limit`): moving to a second count drops events. GPT322 overflows every 1 µs (the trigger); each sample is GPT323's
//! free-running count at 250 MHz, so consecutive samples are 250 apart, or 500 where one was lost.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::dma::{self, Dma};
use embassy_ra::icu::Event;
use embassy_ra::shared::modify_mstp;
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL8 => dma::InterruptHandler;
});

const GPT2_OVF: Event = Event(0x199);
const N: usize = 65_535;
static mut BUF: [u32; N] = [0; N];

fn start(g: pac::gpt32::Gpt32, period: u32) {
    g.gtwp().write_value(pac::gpt32::regs::Gtwp(0xA500));
    g.gtcr().write_value(pac::gpt32::regs::Gtcr(0));
    g.gtuddtyc().write_value(pac::gpt32::regs::Gtuddtyc(0b11));
    g.gtpr().write_value(pac::gpt32::regs::Gtpr(period));
    g.gtcnt().write_value(pac::gpt32::regs::Gtcnt(0));
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut dma = Dma::new(p.DMAC00, Irqs);
    modify_mstp(embassy_ra::pac::MSTP.mstpcre(), |w| {
        w.set_mstpe29(false);
        w.set_mstpe28(false);
    });
    start(pac::GPT322, 249);
    start(pac::GPT323, u32::MAX);
    pac::GPT323.gtcr().write_value(pac::gpt32::regs::Gtcr(1));
    pac::GPT322.gtcr().write_value(pac::gpt32::regs::Gtcr(1));

    let buf = unsafe { &mut *core::ptr::addr_of_mut!(BUF) };
    // Safety: GPT323's GTCNT is a 32-bit register.
    unsafe { dma.read(GPT2_OVF, pac::GPT323.gtcnt().as_ptr() as *const u32, &mut buf[..]) }.await;
    pac::GPT322.gtcr().write_value(pac::gpt32::regs::Gtcr(0));

    let mut worst = (1usize, buf[1].wrapping_sub(buf[0]));
    for i in 1..N {
        let d = buf[i].wrapping_sub(buf[i - 1]);
        if d.abs_diff(250) > worst.1.abs_diff(250) {
            worst = (i, d);
        }
    }
    defmt::info!("worst interval: {=u32} counts at sample {=usize}", worst.1, worst.0);
    defmt::assert!(
        worst.1.abs_diff(250) <= 10,
        "an event was dropped or doubled near sample {=usize}",
        worst.0
    );
    embassy_ra_tests::pass()
}

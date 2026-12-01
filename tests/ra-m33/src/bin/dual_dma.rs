#![no_std]
#![no_main]

//! M33 half of dual_dma: its own DMAC1 channel 0, a 64 KB copy at the same time as the M85's.

use embassy_executor::Spawner;
use embassy_ra::dma::{self, Dma};
use embassy_ra_tests_m33 as _;
use ra_test_mailbox::mailbox;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL8 => dma::InterruptHandler;
});

static mut SRC: [u8; 65536] = [0; 65536];
static mut DST: [u8; 65536] = [0; 65536];

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_secondary();
    let m = mailbox();
    let mut dma = Dma::new(p.DMAC00, Irqs);
    let (src, dst) = unsafe { (&mut *core::ptr::addr_of_mut!(SRC), &mut *core::ptr::addr_of_mut!(DST)) };
    for (i, b) in src.iter_mut().enumerate() {
        *b = (i as u8) ^ 0x5A;
    }
    m.set_stage(1);
    while m.value(15) != 1 {
        core::hint::spin_loop();
    }
    dma.memcpy(&src[..], &mut dst[..]).await;
    m.set_value(0, (src[..] == dst[..]) as u32);
    m.set_stage(2);
    loop {
        cortex_m::asm::wfi();
    }
}

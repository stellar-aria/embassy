#![no_std]
#![no_main]

//! Both cores use "DMAC00" at once: each has its own DMAC (User's Manual 17.2), so both claims
//! succeed and both 64 KB copies are correct.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::cpu::start_secondary;
use embassy_ra::dma::{self, Dma};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use embassy_time::Timer;
use panic_probe as _;
use ra_test_mailbox::mailbox;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL8 => dma::InterruptHandler;
});

static mut SRC: [u8; 65536] = [0; 65536];
static mut DST: [u8; 65536] = [0; 65536];

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let m = mailbox();
    m.clear();
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut dma = Dma::new(p.DMAC00, Irqs);
    let (src, dst) = unsafe { (&mut *core::ptr::addr_of_mut!(SRC), &mut *core::ptr::addr_of_mut!(DST)) };
    for (i, b) in src.iter_mut().enumerate() {
        *b = (i as u8).wrapping_mul(13);
    }
    defmt::unwrap!(start_secondary(0x2210_0000));
    Timer::after_millis(50).await;
    if let Some((file, line)) = m.panic_location() {
        defmt::panic!("M33 panicked at {=str}:{=u32}", file, line);
    }
    defmt::assert!(
        m.stage.load(core::sync::atomic::Ordering::SeqCst) >= 1,
        "the M33 never got its channel"
    );

    m.set_value(15, 1);
    dma.memcpy(&src[..], &mut dst[..]).await;
    defmt::assert!(src[..] == dst[..], "the M85's copy differs");
    Timer::after_millis(50).await;
    if let Some((file, line)) = m.panic_location() {
        defmt::panic!("M33 panicked at {=str}:{=u32}", file, line);
    }
    defmt::assert!(
        m.stage.load(core::sync::atomic::Ordering::SeqCst) >= 2,
        "the M33's copy never finished"
    );
    defmt::assert_eq!(m.value(0), 1, "the M33's copy differs");
    embassy_ra_tests::pass()
}

#![no_std]
#![no_main]

//! DMAC memory copies: bytes, words, an odd count of halfwords, a copy longer than one transfer
//! count (two chunks), and zero length.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::dma::{self, Dma};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL8 => dma::InterruptHandler;
});

static mut SRC: [u8; 100_000] = [0; 100_000];
static mut DST: [u8; 100_000] = [0; 100_000];

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();
    let mut dma = Dma::new(p.DMAC00, Irqs);
    // Safety: the only users of these statics.
    let (src, dst) = unsafe { (&mut *core::ptr::addr_of_mut!(SRC), &mut *core::ptr::addr_of_mut!(DST)) };
    for (i, b) in src.iter_mut().enumerate() {
        *b = (i * 7 + i / 251) as u8;
    }

    let c0 = embassy_ra_tests::cycles();
    dma.memcpy(&src[..4096], &mut dst[..4096]).await;
    let ns = embassy_ra_tests::cycles().wrapping_sub(c0);
    defmt::assert_eq!(src[..4096], dst[..4096]);
    defmt::info!("4096-byte copy: {=u32} ns", ns);

    let wsrc: [u32; 1024] = core::array::from_fn(|i| 0xA5A5_0000 ^ i as u32 * 0x0101);
    let mut wdst = [0u32; 1024];
    dma.memcpy(&wsrc, &mut wdst).await;
    defmt::assert_eq!(wsrc, wdst);

    let hsrc: [u16; 3] = [0x1234, 0xBEEF, 0x0F0F];
    let mut hdst = [0u16; 3];
    dma.memcpy(&hsrc, &mut hdst).await;
    defmt::assert_eq!(hsrc, hdst);

    dst.fill(0);
    dma.memcpy(&src[..], &mut dst[..]).await;
    defmt::assert!(src[..] == dst[..], "100000-byte copy differs");

    let empty: [u8; 0] = [];
    let mut empty_dst: [u8; 0] = [];
    dma.memcpy(&empty, &mut empty_dst).await;
    embassy_ra_tests::pass()
}

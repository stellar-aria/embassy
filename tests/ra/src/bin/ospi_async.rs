#![no_std]
#![no_main]

//! Async program and erase on the EK-RA8M2's flash (embedded-storage-async), waiting on OSPI0's
//! interrupts through a hardware status poll: a 64 KB erase leaves the executor free (a 100 µs
//! ticker keeps ticking), data programmed asynchronously reads back, a dropped erase future
//! leaves the next operation waiting for the part rather than reading a busy one, and the same in
//! 8D.

use core::cell::Cell;

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_futures::poll_once;
use embassy_ra::ospi::flash::{Calibration, Mx25lw51245g, OspiFlash};
use embassy_ra::ospi::{self, Config, Ospi};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use embassy_ra_tests::{ospi_range, ospi_region};
use embassy_time::{Instant, Timer};
use embedded_storage::nor_flash::ReadNorFlash as _;
use embedded_storage_async::nor_flash::NorFlash;
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL10 => ospi::InterruptHandler;
    IEL11 => ospi::InterruptHandler;
});

static mut BUF: [u8; 4096] = [0; 4096];

/// Erase 64 KB asynchronously beside a 100 µs ticker; the ticker must get ≥ 50 % of its ticks.
async fn erase_beside_ticker(flash: &mut OspiFlash<'_, Mx25lw51245g>, at: u32) {
    let (a, b) = ospi_range(at, at + 0x10000);
    let done = Cell::new(false);
    let ticks = Cell::new(0u32);
    let t0 = Instant::now();
    let erase = async {
        let r = NorFlash::erase(flash, a, b).await;
        done.set(true);
        r
    };
    let ticker = async {
        while !done.get() {
            Timer::after_micros(100).await;
            ticks.set(ticks.get() + 1);
        }
    };
    let (r, ()) = join(erase, ticker).await;
    r.unwrap();
    let us = t0.elapsed().as_micros() as u32;
    defmt::info!("64 KB erase: {} us, ticker {} of {} ticks", us, ticks.get(), us / 100);
    defmt::assert!(ticks.get() * 100 * 2 >= us, "the executor was blocked");
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let ospi = Ospi::new_with_reset(
        p.OSPI0_B,
        p.P808,
        p.P104,
        p.P100,
        p.P803,
        p.P103,
        p.P101,
        p.P102,
        p.P800,
        p.P802,
        p.P804,
        p.P801,
        p.P106,
        Config::default(),
    )
    .with_interrupts::<embassy_ra::interrupt::typelevel::IEL10, embassy_ra::interrupt::typelevel::IEL11>(Irqs);
    let mut flash = OspiFlash::new(ospi, Mx25lw51245g).unwrap();
    let buf = unsafe { &mut *core::ptr::addr_of_mut!(BUF) };
    let at = ospi_region(0x03F3_0000);
    let keep = ospi_region(0x03F5_0000);

    for d8 in [false, true] {
        if d8 {
            // Switching right after a dropped erase waits for the part (the erase completes).
            let (a, b) = ospi_range(at, at + 0x1000);
            NorFlash::write(&mut flash, at, &[0u8; 16]).await.unwrap();
            {
                let mut f = core::pin::pin!(NorFlash::erase(&mut flash, a, b));
                defmt::assert!(poll_once(f.as_mut()).is_pending());
            }
            flash
                .enter_d8(Calibration {
                    pattern_offset: ospi_region(0x03FF_F000),
                })
                .unwrap();
            flash.read(at, &mut buf[..16]).unwrap();
            defmt::assert!(buf[..16].iter().all(|&x| x == 0xFF), "the erase finished before 8D");
        }
        erase_beside_ticker(&mut flash, at).await;
        flash.read(at, buf).unwrap();
        defmt::assert!(buf.iter().all(|&x| x == 0xFF), "erased (8D: {})", d8);

        let data: [u8; 4096] = core::array::from_fn(|i| (i as u8).wrapping_mul(13) ^ d8 as u8);
        NorFlash::write(&mut flash, at, &data).await.unwrap();
        flash.read(at, buf).unwrap();
        defmt::assert_eq!(&buf[..], &data[..], "async program (8D: {})", d8);

        // Some data elsewhere, then an erase started and dropped: the next read waits for the part.
        let (a, b) = ospi_range(keep, keep + 0x1000);
        NorFlash::erase(&mut flash, a, b).await.unwrap();
        NorFlash::write(&mut flash, keep, &data[..256]).await.unwrap();
        let (a, b) = ospi_range(at, at + 0x1000);
        {
            let mut f = core::pin::pin!(NorFlash::erase(&mut flash, a, b));
            defmt::assert!(poll_once(f.as_mut()).is_pending());
        }
        flash.read(keep, &mut buf[..256]).unwrap();
        defmt::assert_eq!(&buf[..256], &data[..256], "read after a dropped erase (8D: {})", d8);
        flash.read(at, buf).unwrap();
        defmt::assert!(
            buf.iter().all(|&x| x == 0xFF),
            "the dropped erase finished (8D: {})",
            d8
        );
    }
    embassy_ra_tests::pass()
}

#![no_std]
#![no_main]

//! Two DTC transfers at once on one core, on different slots and events: each completes after its
//! own events.

use core::pin::pin;

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::join::join3;
use embassy_ra::dtc::{self, Dtc, TransferInfo};
use embassy_ra::icu::Event;
use embassy_ra::time::Hertz;
use embassy_ra::{elc, rcc};
use embassy_time::{Duration, Timer, with_timeout};
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL9 => dtc::InterruptHandler;
    IEL10 => dtc::InterruptHandler;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let dtc = Dtc::new(p.DTC0);
    let a: [u32; 4] = [1, 2, 3, 4];
    let b: [u32; 6] = [10, 20, 30, 40, 50, 60];
    let mut da = [0u32; 4];
    let mut db = [0u32; 6];
    let mut ia = pin!(TransferInfo::normal::<u32>(a.as_ptr(), da.as_mut_ptr(), 4, true, true));
    let mut ib = pin!(TransferInfo::normal::<u32>(b.as_ptr(), db.as_mut_ptr(), 6, true, true));

    let ra = async {
        let r = with_timeout(Duration::from_millis(50), unsafe {
            dtc.run::<embassy_ra::interrupt::typelevel::IEL9>(Irqs, Event::ELC_SWEVT0, ia.as_mut())
        })
        .await;
        defmt::assert!(r.is_ok(), "transfer A never completed");
    };
    let rb = async {
        let r = with_timeout(Duration::from_millis(50), unsafe {
            dtc.run::<embassy_ra::interrupt::typelevel::IEL10>(Irqs, Event::ELC_SWEVT1, ib.as_mut())
        })
        .await;
        defmt::assert!(r.is_ok(), "transfer B never completed");
    };
    let fire = async {
        Timer::after_micros(100).await;
        for i in 0..6 {
            if i < 4 {
                elc::software_event(0);
            }
            elc::software_event(1);
            Timer::after_micros(100).await;
        }
    };
    join3(ra, rb, fire).await;
    defmt::assert_eq!(da, a);
    defmt::assert_eq!(db, b);
    embassy_ra_tests::pass()
}

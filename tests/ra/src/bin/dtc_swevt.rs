#![no_std]
#![no_main]

//! An event-driven DTC transfer: each ELC software event moves one word; the transfer (and the
//! CPU interrupt that completes `run`) ends after the 8th, not before.

use core::pin::pin;
use core::sync::atomic::{AtomicBool, Ordering};

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_ra::dtc::{self, Dtc, TransferInfo};
use embassy_ra::icu::Event;
use embassy_ra::time::Hertz;
use embassy_ra::{elc, rcc};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL9 => dtc::InterruptHandler;
});

static mut DST: [u32; 8] = [0; 8];

fn dst(i: usize) -> u32 {
    // Safety: a volatile read of a word the DTC writes.
    unsafe { core::ptr::addr_of!(DST).cast::<u32>().add(i).read_volatile() }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut dtc = Dtc::new(p.DTC0);
    let src: [u32; 8] = core::array::from_fn(|i| 0xC0DE_0000 + i as u32);
    let done = AtomicBool::new(false);
    let mut info = pin!(TransferInfo::normal::<u32>(
        src.as_ptr(),
        core::ptr::addr_of_mut!(DST).cast::<u32>(),
        8,
        true,
        true,
    ));

    let run = async {
        // Safety: src and DST outlive the transfer.
        let r = with_timeout(Duration::from_millis(50), unsafe {
            dtc.run(Irqs, Event::ELC_SWEVT0, info.as_mut())
        })
        .await;
        done.store(true, Ordering::SeqCst);
        defmt::assert!(r.is_ok(), "the DTC transfer never completed");
        Instant::now()
    };
    let fire = async {
        Timer::after_micros(100).await;
        for i in 0..8 {
            if i == 7 {
                defmt::assert!(!done.load(Ordering::SeqCst), "completed after 7 of 8 events");
                for j in 0..7 {
                    defmt::assert_eq!(dst(j), src[j], "word {=usize} after 7 events", j);
                }
                defmt::assert_eq!(dst(7), 0, "word 7 moved before its event");
            }
            elc::software_event(0);
            Timer::after_micros(100).await;
        }
        Instant::now()
    };
    let (_, _) = join(run, fire).await;
    for j in 0..8 {
        defmt::assert_eq!(dst(j), src[j]);
    }
    // IELSR9.DTCE (bit 24) is cleared by the DTC after the last transfer (18.3).
    let ielsr9 = unsafe { (0x4000_C324 as *const u32).read_volatile() };
    defmt::info!("IELSR9 after: {=u32:#x}", ielsr9);
    defmt::assert_eq!(ielsr9 & (1 << 24), 0);
    embassy_ra_tests::pass()
}

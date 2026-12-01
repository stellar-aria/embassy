#![no_std]
#![no_main]

//! IPC under back-pressure: a signal sent while the receiver's ring is full (its slot masked) still
//! arrives, the 20 buffered words come out in order, and a write into a full FIFO is counted as an
//! error on the receiving side instead of jamming its interrupt.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::cpu::start_secondary;
use embassy_ra::ipc::{self, Ipc};
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use embassy_time::Timer;
use panic_probe as _;
use ra_test_mailbox::mailbox;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL5 => ipc::InterruptHandler;
});

/// IPC1TXD0: FIFO 10, CPU0 -> CPU1 (User's Manual 3.2.22).
const IPC1TXD0: *mut u32 = 0x4002_0108 as *mut u32;
/// IPC1STA0.FULL (bit 17).
const IPC1STA0: *const u32 = 0x4002_0100 as *const u32;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let m = mailbox();
    m.clear();
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let _ = pac::IPC;
    let ipc = Ipc::new(p.IPC, Irqs);
    defmt::unwrap!(start_secondary(0x2210_0000));
    Timer::after_millis(50).await;
    defmt::assert!(
        m.stage.load(core::sync::atomic::Ordering::SeqCst) >= 1,
        "the M33 never started"
    );

    for i in 0..20u32 {
        ipc.send(0x1000 + i).await;
    }
    Timer::after_millis(1).await;
    // Ring and FIFO are full now: one more raw write overruns the FIFO (FERR on the M33's side).
    defmt::assert!(
        unsafe { IPC1STA0.read_volatile() } & (1 << 17) != 0,
        "the FIFO isn't full"
    );
    unsafe { IPC1TXD0.write_volatile(0xDEAD) };
    ipc.signal(3);
    m.set_value(15, 1);

    Timer::after_millis(100).await;
    if let Some((file, line)) = m.panic_location() {
        defmt::panic!("M33 panicked at {=str}:{=u32}", file, line);
    }
    defmt::info!(
        "M33: signal {=u32}, in order {=u32}, errors {=u32}, stage {=u32}",
        m.value(0),
        m.value(1),
        m.value(2),
        m.stage.load(core::sync::atomic::Ordering::SeqCst)
    );
    defmt::assert_eq!(m.value(0), 1, "signal 3 was lost while the ring was full");
    defmt::assert_eq!(m.value(1), 1, "the 20 words didn't come out in order");
    defmt::assert!(m.value(2) >= 1, "the FIFO overrun wasn't counted");
    embassy_ra_tests::pass()
}

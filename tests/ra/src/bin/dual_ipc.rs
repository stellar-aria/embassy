#![no_std]
#![no_main]

//! IPC between the cores: 1000 FIFO words round-tripped (the M33 answers w * 3 + 1), then a
//! signal each way. Each core binds IPC_IRQ0 to its own IEL5.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::cpu::start_secondary;
use embassy_ra::ipc::{self, Ipc};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use embassy_time::{Duration, with_timeout};
use panic_probe as _;
use ra_test_mailbox::mailbox;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL5 => ipc::InterruptHandler;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let m = mailbox();
    m.clear();
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    embassy_ra_tests::start_cycle_counter();
    let mut ipc = Ipc::new(p.IPC, Irqs);
    defmt::unwrap!(start_secondary(0x2210_0000));

    let c0 = embassy_ra_tests::cycles();
    for i in 0..1000u32 {
        ipc.send(i).await;
        let r = match with_timeout(Duration::from_millis(100), ipc.recv()).await {
            Ok(r) => r,
            Err(_) => {
                if let Some((file, line)) = m.panic_location() {
                    defmt::panic!("M33 panicked at {=str}:{=u32}", file, line);
                }
                defmt::panic!(
                    "no answer to word {=u32} (M33 stage {=u32})",
                    i,
                    m.stage.load(core::sync::atomic::Ordering::SeqCst)
                );
            }
        };
        defmt::assert_eq!(r, i * 3 + 1);
    }
    let ns = embassy_ra_tests::cycles().wrapping_sub(c0) / 1000;
    defmt::info!("1000 FIFO round trips, {=u32} ns each", ns);

    ipc.signal(2);
    defmt::unwrap!(
        with_timeout(Duration::from_millis(100), ipc.wait(5)).await,
        "no signal 5 from the M33"
    );
    defmt::info!(
        "signals 2 -> 5 ok; M33 stage {=u32}",
        m.stage.load(core::sync::atomic::Ordering::SeqCst)
    );
    embassy_ra_tests::pass()
}

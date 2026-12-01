#![no_std]
#![no_main]

//! M33 half of dual_ipc_overflow: let the M85 fill the ring (16) and the FIFO (4) while this core
//! doesn't receive, then wait for signal 3 (the slot is masked while the ring is full), then take
//! the 20 words in order and report the overrun error the M85's 21st write caused.

use embassy_executor::Spawner;
use embassy_ra::ipc::{self, Ipc};
use embassy_ra_tests_m33 as _;
use embassy_time::{Duration, Timer, with_timeout};
use ra_test_mailbox::mailbox;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL5 => ipc::InterruptHandler;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_secondary();
    let m = mailbox();
    let mut ipc = Ipc::new(p.IPC, Irqs);
    m.set_stage(1);
    while m.value(15) != 1 {
        Timer::after_micros(100).await;
    }
    let signalled = with_timeout(Duration::from_millis(20), ipc.wait(3)).await.is_ok();
    m.set_value(0, signalled as u32);
    let mut in_order = true;
    for i in 0..20u32 {
        match with_timeout(Duration::from_millis(20), ipc.recv()).await {
            Ok(w) => in_order &= w == 0x1000 + i,
            Err(_) => in_order = false,
        }
    }
    m.set_value(1, in_order as u32);
    m.set_value(2, ipc.errors());
    m.set_stage(2);
    loop {
        Timer::after_secs(1).await;
    }
}

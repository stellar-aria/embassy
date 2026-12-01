#![no_std]
#![no_main]

//! M33 half of dual_ipc: echo FIFO words as w * 3 + 1, then answer signal 2 with signal 5.

use embassy_executor::Spawner;
use embassy_ra::ipc::{self, Ipc};
use embassy_ra_tests_m33 as _;
use ra_test_mailbox::mailbox;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL5 => ipc::InterruptHandler;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_secondary();
    let mut ipc = Ipc::new(p.IPC, Irqs);
    let m = mailbox();
    m.set_stage(1);

    for _ in 0..1000 {
        let w = ipc.recv().await;
        ipc.send(w.wrapping_mul(3).wrapping_add(1)).await;
    }
    m.set_stage(2);

    ipc.wait(2).await;
    ipc.signal(5);
    m.set_stage(3);
    loop {
        ipc.wait(7).await;
    }
}

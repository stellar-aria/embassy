#![no_std]
#![no_main]

//! The M33 half of the two-core blinky: toggle LED2 (P303) each time the M85 signals 0.
//! There is no defmt on this core: nothing reads its RTT buffer.

use embassy_executor::Spawner;
use embassy_ra::gpio::{Drive, Level, Output};
use embassy_ra::ipc::{self, Ipc};

embassy_ra::bind_interrupts!(struct Irqs {
    IEL5 => ipc::InterruptHandler;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_secondary();
    let ipc = Ipc::new(p.IPC, Irqs);
    let mut led2 = Output::new(p.P303, Level::Low, Drive::Low);
    loop {
        ipc.wait(0).await;
        led2.toggle();
    }
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {
        cortex_m::asm::wfi();
    }
}

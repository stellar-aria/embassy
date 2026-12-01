#![no_std]
#![no_main]

//! `Ipc` takes the IPC singleton and gives back its slot when dropped: it can be created again.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::ipc::{self, Ipc};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL5 => ipc::InterruptHandler;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    for _ in 0..3 {
        let ipc = Ipc::new(p.IPC.reborrow(), Irqs);
        drop(ipc);
    }
    embassy_ra_tests::pass()
}

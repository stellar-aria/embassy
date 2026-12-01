#![no_std]
#![no_main]

//! Two-core blinky on the EK-RA8M2: the M85 blinks LED1 (P600) every 250 ms and signals the M33
//! over IPC, which toggles LED2 (P303) in step. Run with `./run-dual.sh dual_blinky blinky_m33`,
//! which loads the M33 image (../ra8m2-m33) at 0x2210_0000 first.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::cpu::start_secondary;
use embassy_ra::gpio::{Drive, Level, Output};
use embassy_ra::ipc::{self, Ipc};
use embassy_ra::rcc;
use embassy_ra::time::Hertz;
use embassy_time::Timer;
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL5 => ipc::InterruptHandler;
});

/// The M33 image's vector table (../ra8m2-m33/memory.x).
const M33_VECTORS: u32 = 0x2210_0000;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    let mut led1 = Output::new(p.P600, Level::Low, Drive::Low);
    let ipc = Ipc::new(p.IPC, Irqs);
    defmt::unwrap!(start_secondary(M33_VECTORS));

    let mut count: u32 = 0;
    loop {
        led1.toggle();
        ipc.signal(0);
        count += 1;
        Timer::after_millis(5).await;
        // LED2's output bit (PORT3 PCNTR1.PODR, bit 16 + 3), set by the M33.
        let led2 = embassy_ra::pac::PORT3.pcntr1().read().0 & (1 << (16 + 3)) != 0;
        defmt::info!(
            "blink {=u32}: LED1 {=bool}, LED2 {=bool}",
            count,
            led1.is_set_high(),
            led2
        );
        Timer::after_millis(245).await;
    }
}

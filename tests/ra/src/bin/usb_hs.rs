#![no_std]
#![no_main]

//! USBHS as a device on the EK-RA8M2's J7 (PD07 low selects the device role, EK manual 6.2) at high
//! speed, driven by the host tool: `./run-usb.sh usb_hs usb_hs`. See
//! `embassy_ra_tests::usb_echo`.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::gpio::{Drive, Level, Output};
use embassy_ra::peripherals::USBHS;
use embassy_ra::time::Hertz;
use embassy_ra::{rcc, usb};
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL13 => usb::InterruptHandler<USBHS>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz(Hertz::mhz(24))));
    // Code runs from MRAM: the I-cache on, as an application would have it (with it off, the
    // high-speed isochronous stream, 1024 B every 125 µs, keeps up only in some code layouts).
    cortex_m::Peripherals::take().unwrap().SCB.enable_icache();
    defmt::info!("usb_hs: starting");
    let _role = Output::new(p.PD07, Level::Low, Drive::Low);
    let driver = usb::Driver::new_hs(p.USBHS, Irqs, usb::HsConfig::default());
    embassy_ra_tests::usb_echo::run(
        driver,
        embassy_ra_tests::usb_echo::Options {
            pid: 0xCAFF,
            product: "usb_hs",
            bulk_mps: 512,
            int_mps: 64,
            ep0_mps: 64,
            iso_mps: 1024,
        },
    )
    .await;
    embassy_ra_tests::pass()
}

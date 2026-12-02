#![no_std]
#![no_main]

//! `usb_fs` with an 8-byte endpoint 0 (DCPMAXP from the stack's `max_packet_size_0`). USBFS as a
//! device on the EK-RA8M2's J11 (P500 low selects the device role, EK manual 5.4.1),
//! driven by the host tool: `./run-usb.sh usb_fs_ep0_8 usb_fs_ep0_8`. See `embassy_ra_tests::usb_echo`.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::gpio::{Drive, Level, Output};
use embassy_ra::peripherals::USBFS;
use embassy_ra::time::Hertz;
use embassy_ra::{rcc, usb};
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL12 => usb::InterruptHandler<USBFS>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    defmt::info!("usb_fs_ep0_8: starting");
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz_usb(Hertz::mhz(24))));
    // Code runs from MRAM: the I-cache on, as an application would have it (with it off, the
    // isochronous streams keep up only in some code layouts).
    cortex_m::Peripherals::take().unwrap().SCB.enable_icache();
    let _role = Output::new(p.P500, Level::Low, Drive::Low);
    let driver = usb::Driver::new_fs(p.USBFS, Irqs, p.P814, p.P815);
    embassy_ra_tests::usb_echo::run(
        driver,
        embassy_ra_tests::usb_echo::Options {
            pid: 0xCAFD,
            product: "usb_fs_ep0_8",
            bulk_mps: 64,
            int_mps: 8,
            ep0_mps: 8,
            iso_mps: 192,
        },
    )
    .await;
    embassy_ra_tests::pass()
}

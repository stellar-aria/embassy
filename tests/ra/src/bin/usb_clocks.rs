#![no_std]
#![no_main]

//! PLL2 for USB under `pll_1ghz_usb`: locked (OSCSF.PLL2SF), PLL2Q = 480 MHz; USBCLK switched to
//! PLL2Q / 10 (USBCKCR = 1001, USBCKDIVCR = 0111, 9.2.44); and USBFS's module clock running
//! (SYSCFG.SCKE reads back 1 once MSTPB11 is cleared, 36.3.1).

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::time::Hertz;
use embassy_ra::{pac, rcc};
use panic_probe as _;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let _p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz_usb(Hertz::mhz(24))));
    defmt::assert_eq!(rcc::clocks().pll2q, Hertz(480_000_000));
    defmt::assert_ne!(pac::SYSC.oscsf().read().0 & (1 << 6), 0, "PLL2 not locked");
    embassy_ra::usb::__test_usbfs_clock_on();
    defmt::assert_eq!(pac::SYSC.usbckcr().read().0 & 0xCF, 0b1001, "USBCKCR");
    defmt::assert_eq!(pac::SYSC.usbckdivcr().read().0, 0b0111, "USBCKDIVCR");
    defmt::assert_eq!(pac::MSTP.mstpcrb().read().0 & (1 << 11), 0, "USBFS module-stopped");
    defmt::assert_ne!(pac::USBFS.syscfg().read().0 & (1 << 10), 0, "SCKE");
    // With USBHS running, starting USBFS again (USBCLK already right) must leave USBHS alone: the
    // USBCLK switch module-stops both, so it may only run when the clock actually changes.
    const B11: u32 = 1 << 11;
    const B12: u32 = 1 << 12;
    pac::MSTP.mstpcrb().modify(|v| v.0 &= !B12);
    while pac::MSTP.mstpcrb().read().0 & B12 != 0 {}
    embassy_ra::usb::__test_usbfs_clock_on();
    defmt::assert_eq!(
        pac::MSTP.mstpcrb().read().0 & B12,
        0,
        "USBHS module-stopped by a USBFS start"
    );
    defmt::assert_eq!(pac::MSTP.mstpcrb().read().0 & B11, 0, "USBFS module-stopped");
    pac::MSTP.mstpcrb().modify(|v| v.0 |= B12);
    embassy_ra::usb::__test_usbfs_clock_off();
    defmt::assert_ne!(pac::MSTP.mstpcrb().read().0 & (1 << 11), 0, "USBFS still running");
    embassy_ra_tests::pass()
}

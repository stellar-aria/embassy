//! USB device: USBFS (User's Manual section 36) and USBHS (section 37), one driver for Renesas's
//! pipe-based USB controller.
//!
//! USBFS needs USBCLK = 48 MHz (36.1, 9.10.15), taken here from PLL2Q (see
//! [`crate::rcc::Config::pll_1ghz_usb`]); USBHS's PHY runs from the main oscillator.

mod driver;
mod fs;
mod hs;
pub(crate) mod pipes;

pub use driver::{Bus, ControlPipe, Driver, Endpoint, In, InterruptHandler, Out};
pub use hs::{HsConfig, hs_speed};
pub use pipes::Speed;

use crate::time::Hertz;

/// USBCKDIVCR.USBCKDIV codes and their divisions (9.2.39).
const USBCKDIV: [(u8, u32); 10] = [
    (0b0000, 1),
    (0b0001, 2),
    (0b0101, 3),
    (0b0010, 4),
    (0b0110, 5),
    (0b0011, 6),
    (0b0100, 8),
    (0b0111, 10),
    (0b1000, 16),
    (0b1001, 32),
];

/// The USBCKDIV code that divides `source` to exactly 48 MHz, if one does.
pub(crate) fn usbclk_plan(source: Hertz) -> Option<u8> {
    USBCKDIV
        .iter()
        .find(|&&(_, d)| source.0 != 0 && source.0 % d == 0 && source.0 / d == 48_000_000)
        .map(|&(c, _)| c)
}

pub(crate) mod sealed {
    use super::driver::{Ctr, State, Sts0};
    use super::pipes::{PipePlan, Speed};
    use crate::icu::Event;

    /// What differs between USBFS and USBHS.
    pub trait Instance {
        /// Claim-table index, ICU event of the main interrupt.
        const INDEX: u16;
        const EVENT: Event;
        /// USBHS (PIPEBUF buffers, 32-bit FIFO, PHY).
        const HS: bool;
        fn state() -> &'static State;
        /// Clock, module and controller on (USBE set, pull-up off), allowed up to `cap`.
        fn start(cap: Speed);
        /// Controller and clock off, module stopped.
        fn stop();
        /// Turn the D+ pull-up on (connect).
        fn attach();
        /// Read `buf.len()` bytes of the selected FIFO (the packet's length).
        fn read_fifo(buf: &mut [u8]);
        /// Write `data` into the selected FIFO.
        fn write_fifo(data: &[u8]);
        /// PIPEBUF for `plan` (USBHS; USBFS has fixed buffers).
        fn pipe_buffer(plan: &PipePlan);

        // Register operations, from `driver::common_ops!` over the instance's PAC module.
        fn sts0() -> Sts0;
        /// Clear the `EV_*` events in INTSTS0.
        fn clear_sts0(ev: u16);
        /// Enabled pipes' BRDY / BEMP flags (bit n = pipe n), cleared.
        fn take_brdy() -> u16;
        fn take_bemp() -> u16;
        fn set_pipe_irqs(mask: u16, on: bool);
        /// Interrupt flags cleared and the driver's interrupts enabled; the DCP at 64 bytes.
        fn irq_init();
        fn set_device_mode();
        fn set_usbe(on: bool);
        fn set_dprpu(on: bool);
        fn wakeup();
        fn select_fifo(pipe: u8, isel: bool);
        fn fifo_selected(pipe: u8, isel: bool) -> bool;
        fn fifo_ready() -> bool;
        fn fifo_len() -> usize;
        fn fifo_bclr();
        fn fifo_bval();
        /// DCPMAXP = `mps`, the DCP buffer cleared.
        fn set_dcp_mps(mps: u16);
        /// CFIFO off `pipe` if it's the current one.
        fn deselect(pipe: u8);
        fn request() -> [u8; 8];
        /// Pipe `n`'s control register (0: DCPCTR).
        fn ctr(n: u8) -> Ctr;
        /// Write PID `pid` to pipe `n` (0: the DCP), the action bits 0.
        fn write_pid(n: u8, pid: u8);
        fn set_ccpl();
        fn sqclr(n: u8);
        fn aclrm(n: u8, on: bool);
        fn pipe_config(plan: &PipePlan);
        fn usbaddr() -> u8;
    }
}

/// A USB controller: [`crate::peripherals::USBFS`] or [`crate::peripherals::USBHS`].
#[allow(private_bounds)]
pub trait Instance: sealed::Instance + crate::PeripheralType + 'static {}

/// A pin that can carry controller `T`'s VBUS sense input (USB_VBUS / USBHS_VBUS).
pub trait VbusPin<T: crate::PeripheralType>: crate::gpio::Pin {
    /// PmnPFS.PSEL for the function.
    fn psel(&self) -> u8;
}

macro_rules! impl_usb_pin {
    ($pin:ident, $inst:ident, $psel:expr) => {
        impl VbusPin<crate::peripherals::$inst> for crate::peripherals::$pin {
            fn psel(&self) -> u8 {
                $psel
            }
        }
    };
}
foreach_usb_pin!(impl_usb_pin);

#[cfg_attr(test, allow(dead_code))]
/// MSTPCRB.MSTPB11: USBFS (ch17).
const MSTPB_USBFS: u32 = 1 << 11;

/// The USBCKDIV code that makes USBCLK 48 MHz from PLL2Q; panics if there is none.
#[cfg(not(test))]
pub(crate) fn usbfs_usbclk_div() -> u8 {
    let q = crate::rcc::clocks().pll2q;
    usbclk_plan(q).unwrap_or_else(|| {
        panic!(
            "embassy-ra: USBFS needs PLL2Q at a multiple of 48 MHz (rcc::Config::pll_1ghz_usb); it's {} Hz",
            q.0
        )
    })
}

/// USBCLK = PLL2Q / (whatever gives 48 MHz), then USBFS out of module stop once it's stable.
/// Panics if PLL2Q can't give 48 MHz.
#[cfg(not(test))]
pub(crate) fn usbfs_clock_on() {
    let div = usbfs_usbclk_div();
    crate::rcc::set_usbclk(crate::rcc::UsbClkSrc::Pll2Q, div);
    crate::shared::modify_mstp(crate::shared::MstpReg::B, |v| v & !MSTPB_USBFS);
    while crate::pac::MSTP.mstpcrb().read().0 & MSTPB_USBFS != 0 {}
    let r = crate::pac::USBFS;
    r.syscfg().modify(|w| w.set_scke(true));
    // SCKE reads back 1 once the clock runs (36.2.1 note).
    while !r.syscfg().read().scke() {}
}

/// Stop USBFS's clock and module-stop it, once any edge interrupt output is through
/// (SOFCFG.EDGESTS = 0, 36.2.15 note 1).
#[cfg(not(test))]
pub(crate) fn usbfs_clock_off() {
    let r = crate::pac::USBFS;
    let mut n = 0u32;
    while r.sofcfg().read().edgests() {
        n += 1;
        assert!(n < 1_000_000, "embassy-ra: USBFS edge interrupt output stuck");
    }
    r.syscfg().modify(|w| w.set_scke(false));
    crate::shared::modify_mstp(crate::shared::MstpReg::B, |v| v | MSTPB_USBFS);
    while crate::pac::MSTP.mstpcrb().read().0 & MSTPB_USBFS == 0 {}
}

#[cfg(test)]
pub(crate) fn usbfs_clock_on() {
    unreachable!("host tests start no USB")
}
#[cfg(test)]
pub(crate) fn usbfs_clock_off() {}

/// For the hardware tests.
#[cfg(all(feature = "_test", not(test)))]
#[doc(hidden)]
pub fn __test_usbfs_clock_on() {
    usbfs_clock_on()
}

/// For the hardware tests.
#[cfg(all(feature = "_test", not(test)))]
#[doc(hidden)]
pub fn __test_usbfs_clock_off() {
    usbfs_clock_off()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::time::Hertz;

    #[test]
    fn usbclk_48mhz_only() {
        // USBCKDIVCR codes (9.2.39): /1 0000, /10 0111.
        assert_eq!(usbclk_plan(Hertz(480_000_000)), Some(0b0111));
        assert_eq!(usbclk_plan(Hertz(48_000_000)), Some(0b0000));
        assert_eq!(usbclk_plan(Hertz(96_000_000)), Some(0b0001));
        assert_eq!(usbclk_plan(Hertz(333_333_333)), None);
        assert_eq!(usbclk_plan(Hertz(0)), None);
    }
}

//! USB device: USBFS (User's Manual section 36) and USBHS (section 37), one driver for Renesas's
//! pipe-based USB controller.
//!
//! USBFS needs USBCLK = 48 MHz (36.1, 9.10.15), taken here from PLL2Q (see
//! [`crate::rcc::Config::pll_1ghz_usb`]); USBHS's PHY runs from the main oscillator.

pub(crate) mod pipes;

use crate::time::Hertz;

/// USBCKDIVCR.USBCKDIV codes and their divisions (9.2.x).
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

mod sealed {
    pub trait Instance {}
}

/// A USB controller: [`crate::peripherals::USBFS`] or [`crate::peripherals::USBHS`].
#[allow(private_bounds)]
pub trait Instance: sealed::Instance + crate::PeripheralType + 'static {}

impl sealed::Instance for crate::peripherals::USBFS {}
impl Instance for crate::peripherals::USBFS {}
impl sealed::Instance for crate::peripherals::USBHS {}
impl Instance for crate::peripherals::USBHS {}

/// A pin that can carry controller `T`'s VBUS sense input (USB_VBUS / USBHS_VBUS).
pub trait VbusPin<T: Instance>: crate::gpio::Pin {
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
#[cfg_attr(test, allow(dead_code))]
/// SYSCFG.SCKE (36.2.1): USBFS's 48 MHz clock enable.
const SYSCFG_SCKE: u16 = 1 << 10;

/// USBCLK = PLL2Q / (whatever gives 48 MHz), then USBFS out of module stop once it's stable.
/// Panics if PLL2Q can't give 48 MHz.
#[cfg(not(test))]
pub(crate) fn usbfs_clock_on() {
    let q = crate::rcc::clocks().pll2q;
    let div = usbclk_plan(q).unwrap_or_else(|| {
        panic!(
            "embassy-ra: USBFS needs PLL2Q at a multiple of 48 MHz (rcc::Config::pll_1ghz_usb); it's {} Hz",
            q.0
        )
    });
    crate::rcc::set_usbclk(crate::rcc::UsbClkSrc::Pll2Q, div);
    crate::shared::modify_mstp(crate::shared::MstpReg::B, |v| v & !MSTPB_USBFS);
    while crate::pac::MSTP.mstpcrb().read().0 & MSTPB_USBFS != 0 {}
    let r = crate::pac::USBFS;
    r.syscfg().modify(|v| v.0 |= SYSCFG_SCKE);
    // SCKE reads back 1 once the clock runs (36.2.1 note).
    while r.syscfg().read().0 & SYSCFG_SCKE == 0 {}
}

/// Stop USBFS's clock and module-stop it.
#[cfg(not(test))]
pub(crate) fn usbfs_clock_off() {
    crate::pac::USBFS.syscfg().modify(|v| v.0 &= !SYSCFG_SCKE);
    crate::shared::modify_mstp(crate::shared::MstpReg::B, |v| v | MSTPB_USBFS);
    while crate::pac::MSTP.mstpcrb().read().0 & MSTPB_USBFS == 0 {}
}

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
        // USBCKDIVCR codes (9.2.x): /1 0000, /10 0111.
        assert_eq!(usbclk_plan(Hertz(480_000_000)), Some(0b0111));
        assert_eq!(usbclk_plan(Hertz(48_000_000)), Some(0b0000));
        assert_eq!(usbclk_plan(Hertz(96_000_000)), Some(0b0001));
        assert_eq!(usbclk_plan(Hertz(333_333_333)), None);
        assert_eq!(usbclk_plan(Hertz(0)), None);
    }
}

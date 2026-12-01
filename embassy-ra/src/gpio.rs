//! General-purpose input and output.
//!
//! Pin direction and level go through the port registers (PCNTR1–3); everything else (pull-up,
//! drive, open drain, peripheral function) through the pin's PmnPFS register, which sits behind
//! the PWPR write protect.

use core::convert::Infallible;

use embassy_hal_internal::{Peri, PeripheralType, impl_peripheral};

use crate::pac;
use crate::pac::port_v1::Port;

/// A digital logic level.
#[derive(Debug, Eq, PartialEq, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Level {
    Low,
    High,
}

impl From<bool> for Level {
    fn from(val: bool) -> Self {
        if val { Self::High } else { Self::Low }
    }
}

impl From<Level> for bool {
    fn from(level: Level) -> bool {
        level == Level::High
    }
}

/// Input pull. RA ports have pull-ups only.
#[derive(Debug, Eq, PartialEq, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Pull {
    None,
    Up,
}

/// Output drive strength (PmnPFS.DSCR).
#[derive(Debug, Eq, PartialEq, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Drive {
    Low,
    Middle,
    /// High drive, for high-speed signals.
    HighSpeedHigh,
    High,
}

impl Drive {
    const fn dscr(self) -> u32 {
        match self {
            Self::Low => 0,
            Self::Middle => 1,
            Self::HighSpeedHigh => 2,
            Self::High => 3,
        }
    }
}

// PmnPFS fields.
const PFS_PDR: u32 = 1 << 2;
const PFS_EOFR_MASK: u32 = 0b11 << 12;
const PFS_ISEL: u32 = 1 << 14;
const PFS_ASEL: u32 = 1 << 15;

/// PmnPFS's value after reset (User's Manual 20.2.5, note 1): 0 except for these pins.
pub(crate) const fn pfs_reset_value(port: u8, pin: u8) -> u32 {
    match (port, pin) {
        (2, 1) => 0x0000_0010,
        (2, 8) => 0x0001_0010,
        (2, 9) => 0x0001_0400,
        (2, 10) => 0x0001_0410,
        (2, 11) => 0x0001_0010,
        (8, 14) | (8, 15) => 0x1301_0000,
        _ => 0,
    }
}
const PFS_PCR: u32 = 1 << 4;
const PFS_NCODR: u32 = 1 << 6;
const PFS_DSCR_SHIFT: u32 = 10;
const PFS_DSCR_MASK: u32 = 0b11 << PFS_DSCR_SHIFT;
const PFS_PMR: u32 = 1 << 16;
const PFS_PSEL_SHIFT: u32 = 24;
const PFS_PSEL_MASK: u32 = 0b1_1111 << PFS_PSEL_SHIFT;

// PWPR fields.
const PWPR_PFSWE: u8 = 1 << 6;
const PWPR_B0WI: u8 = 1 << 7;

/// Port register blocks are 0x20 apart from PORT0. Ports 1–4 have extra event registers after
/// PCNTR3, but PCNTR1–3 sit at the same offsets in both layouts.
const PORT_STRIDE: usize = 0x20;

/// Read-modify-write a pin's PmnPFS: unlock PWPR (B0WI = 0, then PFSWE = 1), write, relock
/// (PFSWE = 0, then B0WI = 1), all under the HAL's cross-core lock: PWPR is one register for
/// both cores, so no other writer on either core may see it open or relock it mid-write.
fn modify_pfs(port: u8, pin: u8, f: impl FnOnce(u32) -> u32) {
    let pwpr = pac::PFS.pwpr_s();
    let pfs = pac::PFS.pfs(port as usize * 16 + pin as usize);
    crate::shared::with_register_lock(|| {
        pwpr.write_value(pac::pfs::regs::PwprS(0));
        pwpr.write_value(pac::pfs::regs::PwprS(PWPR_PFSWE));
        let v = pfs.read().0;
        pfs.write_value(pac::pfs::regs::Pfs(f(v)));
        pwpr.write_value(pac::pfs::regs::PwprS(0));
        pwpr.write_value(pac::pfs::regs::PwprS(PWPR_B0WI));
    });
}

pub(crate) trait SealedPin {
    fn port_pin(&self) -> (u8, u8);

    #[inline]
    fn block(&self) -> Port {
        let base = pac::PORT0.as_ptr() as usize + self.port_pin().0 as usize * PORT_STRIDE;
        // Safety: every RA8M2 port 0–D is a PORT block at PORT0 + port × 0x20.
        unsafe { Port::from_ptr(base as _) }
    }

    #[inline]
    fn bit(&self) -> u32 {
        1 << self.port_pin().1
    }

    /// Route the pin to peripheral function `psel` (PmnPFS.PSEL, the manual's pin function
    /// table) and hand it to that peripheral (PMR = 1).
    #[allow(dead_code)]
    fn set_peripheral_function(&self, psel: u8) {
        let (port, pin) = self.port_pin();
        modify_pfs(port, pin, |v| {
            // Select the function with PMR clear, then switch PMR on.
            (v & !(PFS_PSEL_MASK | PFS_PMR)) | ((psel as u32) << PFS_PSEL_SHIFT)
        });
        modify_pfs(port, pin, |v| v | PFS_PMR);
    }
}

/// A GPIO pin.
#[allow(private_bounds)]
pub trait Pin: PeripheralType + Into<AnyPin> + SealedPin + Sized + 'static {
    /// The port number (0–13; ports A–D are 10–13).
    fn port(&self) -> u8 {
        self.port_pin().0
    }
    /// The pin number within the port.
    fn pin(&self) -> u8 {
        self.port_pin().1
    }
}

/// Any pin, its type erased.
pub struct AnyPin {
    port: u8,
    pin: u8,
}

impl_peripheral!(AnyPin);

impl AnyPin {
    /// Unsafely create an `AnyPin` for `port` and `pin`.
    ///
    /// # Safety
    ///
    /// The pin must exist, and no other driver may be using it.
    pub unsafe fn steal(port: u8, pin: u8) -> Peri<'static, Self> {
        unsafe { Peri::new_unchecked(Self { port, pin }) }
    }
}

impl SealedPin for AnyPin {
    fn port_pin(&self) -> (u8, u8) {
        (self.port, self.pin)
    }
}
impl Pin for AnyPin {}

/// Route `pin` to peripheral function `psel`, for drivers.
#[allow(dead_code)]
pub(crate) fn set_peripheral_function(pin: &impl Pin, psel: u8) {
    pin.set_peripheral_function(psel);
}

/// A peripheral's pins agree on their pin group (20.6: "When assigning IIC, SPI, SSIE, and SDHI
/// functionality, select the functional pins having the same suffix"); else the first two pins
/// (by role, `"SCK"`) that differ, with their groups.
pub(crate) fn check_groups(pins: &[(&'static str, Option<char>)]) -> Result<(), GroupMismatch> {
    let mut seen: Option<(&'static str, char)> = None;
    for &(role, g) in pins {
        let Some(g) = g else { continue };
        match seen {
            Some((r, s)) if s != g => {
                return Err(GroupMismatch {
                    a: (r, s),
                    b: (role, g),
                });
            }
            Some(_) => {}
            None => seen = Some((role, g)),
        }
    }
    Ok(())
}

/// Two of a peripheral's pins from different pin groups: (role, group) each.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[doc(hidden)]
pub struct GroupMismatch {
    pub a: (&'static str, char),
    pub b: (&'static str, char),
}

/// A pin routed to a peripheral function for a driver: claimed and routed on creation, back to
/// its reset state and released on drop.
pub(crate) struct PeripheralPin<'d> {
    pin: Peri<'d, AnyPin>,
}

impl<'d> PeripheralPin<'d> {
    /// Claim `pin` (panics if the other core holds it) and route it to function `psel` with drive
    /// capability `drive`, with no analog input, IRQ input or event output left from before.
    pub(crate) fn new(pin: Peri<'d, impl Pin>, psel: u8, drive: Drive) -> Self {
        Self::new_with_pull(pin, psel, drive, false)
    }

    /// [`Self::new`], with the pin's pull-up (PCR) on if `pullup`.
    pub(crate) fn new_with_pull(pin: Peri<'d, impl Pin>, psel: u8, drive: Drive, pullup: bool) -> Self {
        let pin: Peri<'d, AnyPin> = pin.into();
        let (port, n) = pin.port_pin();
        crate::claim::claim_or_panic(crate::claim::Resource::Pin { port, pin: n });
        let pcr = if pullup { PFS_PCR } else { 0 };
        modify_pfs(port, n, |v| {
            let keep =
                PFS_PMR | PFS_PSEL_MASK | PFS_ASEL | PFS_ISEL | PFS_EOFR_MASK | PFS_PDR | PFS_DSCR_MASK | PFS_PCR;
            (v & !keep) | drive.dscr() << PFS_DSCR_SHIFT | pcr
        });
        pin.set_peripheral_function(psel);
        Self { pin }
    }
}

impl<'d> PeripheralPin<'d> {
    /// Claim `pin` (panics if the other core holds it) and hand it to the analog input it carries:
    /// PMR = 0, PDR = 0, PSEL = 0, no pull-up (20.2, ASEL), no IRQ input or event output, then
    /// ASEL = 1 (20.6 note 4).
    pub(crate) fn new_analog(pin: Peri<'d, impl Pin>) -> Self {
        let pin: Peri<'d, AnyPin> = pin.into();
        let (port, n) = pin.port_pin();
        crate::claim::claim_or_panic(crate::claim::Resource::Pin { port, pin: n });
        modify_pfs(port, n, |v| {
            v & !(PFS_PMR | PFS_PSEL_MASK | PFS_ASEL | PFS_ISEL | PFS_EOFR_MASK | PFS_PDR | PFS_PCR)
        });
        modify_pfs(port, n, |v| v | PFS_ASEL);
        Self { pin }
    }
}

impl Drop for PeripheralPin<'_> {
    fn drop(&mut self) {
        let (port, pin) = self.pin.port_pin();
        // Take the pin from the peripheral (PMR = 0) before changing PSEL (20.6, note 1).
        modify_pfs(port, pin, |v| v & !PFS_PMR);
        modify_pfs(port, pin, |_| pfs_reset_value(port, pin));
        crate::claim::release_own(crate::claim::Resource::Pin { port, pin });
    }
}

/// A pin that can be switched between input and output at runtime.
pub struct Flex<'d> {
    pin: Peri<'d, AnyPin>,
}

impl<'d> Flex<'d> {
    /// Take `pin` as a general I/O pin. It starts as an input, no pull-up, as after reset.
    ///
    /// Panics if the other core holds the pin (see [`crate::claim`]).
    pub fn new(pin: Peri<'d, impl Pin>) -> Self {
        let pin: Peri<'d, AnyPin> = pin.into();
        let (port, n) = pin.port_pin();
        crate::claim::claim_or_panic(crate::claim::Resource::Pin { port, pin: n });
        // Plain digital I/O, whatever a previous program left: no peripheral function, no analog
        // input, no IRQ input, no event output.
        modify_pfs(port, n, |v| {
            v & !(PFS_PMR | PFS_PSEL_MASK | PFS_ASEL | PFS_ISEL | PFS_EOFR_MASK)
        });
        let mut flex = Self { pin };
        flex.set_as_input(Pull::None);
        flex
    }

    fn set_direction(&mut self, output: bool) {
        // Through the pin's own PmnPFS.PDR, not PCNTR1: PCNTR1 also holds every other pin's
        // direction and output level on the port, and the other core may own and drive those
        // (a read-modify-write of it undoes their PCNTR3 set/reset writes).
        let (port, pin) = self.pin.port_pin();
        modify_pfs(port, pin, |v| if output { v | PFS_PDR } else { v & !PFS_PDR });
    }

    /// Make the pin an input.
    pub fn set_as_input(&mut self, pull: Pull) {
        self.set_pull(pull);
        self.set_direction(false);
    }

    /// Make the pin a push-pull output at `drive`. Set the level first to avoid a glitch.
    pub fn set_as_output(&mut self, drive: Drive) {
        let (port, pin) = self.pin.port_pin();
        modify_pfs(port, pin, |v| {
            (v & !(PFS_DSCR_MASK | PFS_NCODR | PFS_PCR)) | (drive.dscr() << PFS_DSCR_SHIFT)
        });
        self.set_direction(true);
    }

    /// Set the input pull-up.
    pub fn set_pull(&mut self, pull: Pull) {
        let (port, pin) = self.pin.port_pin();
        modify_pfs(port, pin, |v| match pull {
            Pull::None => v & !PFS_PCR,
            Pull::Up => v | PFS_PCR,
        });
    }

    /// Drive the output high.
    #[inline]
    pub fn set_high(&mut self) {
        // PCNTR3.POSR (15:0) sets the output bit; no read-modify-write.
        self.pin
            .block()
            .pcntr3()
            .write_value(pac::port_v1::regs::Pcntr3(self.pin.bit()));
    }

    /// Drive the output low.
    #[inline]
    pub fn set_low(&mut self) {
        // PCNTR3.PORR (31:16) clears the output bit.
        self.pin
            .block()
            .pcntr3()
            .write_value(pac::port_v1::regs::Pcntr3(self.pin.bit() << 16));
    }

    /// Drive the output to `level`.
    #[inline]
    pub fn set_level(&mut self, level: Level) {
        match level {
            Level::Low => self.set_low(),
            Level::High => self.set_high(),
        }
    }

    /// Toggle the output level.
    #[inline]
    pub fn toggle(&mut self) {
        if self.is_set_high() {
            self.set_low()
        } else {
            self.set_high()
        }
    }

    /// Is the output set high (PCNTR1.PODR)?
    #[inline]
    pub fn is_set_high(&self) -> bool {
        self.pin.block().pcntr1().read().0 & (self.pin.bit() << 16) != 0
    }

    /// Is the output set low?
    #[inline]
    pub fn is_set_low(&self) -> bool {
        !self.is_set_high()
    }

    /// Is the pin's input level high (PCNTR2.PIDR)?
    #[inline]
    pub fn is_high(&self) -> bool {
        self.pin.block().pcntr2().read().0 & self.pin.bit() != 0
    }

    /// Is the pin's input level low?
    #[inline]
    pub fn is_low(&self) -> bool {
        !self.is_high()
    }

    /// The pin's input level.
    #[inline]
    pub fn get_level(&self) -> Level {
        self.is_high().into()
    }
}

impl Drop for Flex<'_> {
    /// Return the pin to its reset state (an input for most pins; the documented reset function
    /// for P201, P208–P211, P814 and P815).
    fn drop(&mut self) {
        self.set_direction(false);
        let (port, pin) = self.pin.port_pin();
        // The PDR bit (2) mirrors the port's direction; keep it as set_direction left it.
        modify_pfs(port, pin, |v| (v & PFS_PDR) | pfs_reset_value(port, pin));
        crate::claim::release_own(crate::claim::Resource::Pin { port, pin });
    }
}

/// An input pin.
pub struct Input<'d> {
    pin: Flex<'d>,
}

impl<'d> Input<'d> {
    pub fn new(pin: Peri<'d, impl Pin>, pull: Pull) -> Self {
        let mut pin = Flex::new(pin);
        pin.set_as_input(pull);
        Self { pin }
    }
    #[inline]
    pub fn is_high(&self) -> bool {
        self.pin.is_high()
    }
    #[inline]
    pub fn is_low(&self) -> bool {
        self.pin.is_low()
    }
    #[inline]
    pub fn get_level(&self) -> Level {
        self.pin.get_level()
    }
}

/// A push-pull output pin.
pub struct Output<'d> {
    pin: Flex<'d>,
}

impl<'d> Output<'d> {
    pub fn new(pin: Peri<'d, impl Pin>, initial: Level, drive: Drive) -> Self {
        let mut pin = Flex::new(pin);
        pin.set_level(initial);
        pin.set_as_output(drive);
        Self { pin }
    }
    #[inline]
    pub fn set_high(&mut self) {
        self.pin.set_high()
    }
    #[inline]
    pub fn set_low(&mut self) {
        self.pin.set_low()
    }
    #[inline]
    pub fn set_level(&mut self, level: Level) {
        self.pin.set_level(level)
    }
    #[inline]
    pub fn toggle(&mut self) {
        self.pin.toggle()
    }
    #[inline]
    pub fn is_set_high(&self) -> bool {
        self.pin.is_set_high()
    }
    #[inline]
    pub fn is_set_low(&self) -> bool {
        self.pin.is_set_low()
    }
}

macro_rules! impl_pin {
    ($name:ident, $port:expr, $pin:expr) => {
        impl SealedPin for crate::peripherals::$name {
            #[inline]
            fn port_pin(&self) -> (u8, u8) {
                ($port, $pin)
            }
        }
        impl Pin for crate::peripherals::$name {}
        impl From<crate::peripherals::$name> for AnyPin {
            fn from(_: crate::peripherals::$name) -> Self {
                Self {
                    port: $port,
                    pin: $pin,
                }
            }
        }
    };
}

foreach_pin!(impl_pin);

mod eh1 {
    use super::*;

    impl embedded_hal_1::digital::ErrorType for Flex<'_> {
        type Error = Infallible;
    }
    impl embedded_hal_1::digital::InputPin for Flex<'_> {
        fn is_high(&mut self) -> Result<bool, Infallible> {
            Ok(Flex::is_high(self))
        }
        fn is_low(&mut self) -> Result<bool, Infallible> {
            Ok(Flex::is_low(self))
        }
    }
    impl embedded_hal_1::digital::OutputPin for Flex<'_> {
        fn set_high(&mut self) -> Result<(), Infallible> {
            Flex::set_high(self);
            Ok(())
        }
        fn set_low(&mut self) -> Result<(), Infallible> {
            Flex::set_low(self);
            Ok(())
        }
    }
    impl embedded_hal_1::digital::StatefulOutputPin for Flex<'_> {
        fn is_set_high(&mut self) -> Result<bool, Infallible> {
            Ok(Flex::is_set_high(self))
        }
        fn is_set_low(&mut self) -> Result<bool, Infallible> {
            Ok(Flex::is_set_low(self))
        }
    }

    impl embedded_hal_1::digital::ErrorType for Input<'_> {
        type Error = Infallible;
    }
    impl embedded_hal_1::digital::InputPin for Input<'_> {
        fn is_high(&mut self) -> Result<bool, Infallible> {
            Ok(Input::is_high(self))
        }
        fn is_low(&mut self) -> Result<bool, Infallible> {
            Ok(Input::is_low(self))
        }
    }

    impl embedded_hal_1::digital::ErrorType for Output<'_> {
        type Error = Infallible;
    }
    impl embedded_hal_1::digital::OutputPin for Output<'_> {
        fn set_high(&mut self) -> Result<(), Infallible> {
            Output::set_high(self);
            Ok(())
        }
        fn set_low(&mut self) -> Result<(), Infallible> {
            Output::set_low(self);
            Ok(())
        }
    }
    impl embedded_hal_1::digital::StatefulOutputPin for Output<'_> {
        fn is_set_high(&mut self) -> Result<bool, Infallible> {
            Ok(Output::is_set_high(self))
        }
        fn is_set_low(&mut self) -> Result<bool, Infallible> {
            Ok(Output::is_set_low(self))
        }
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn pfs_reset_values() {
        use super::pfs_reset_value as r;
        assert_eq!(r(2, 1), 0x0000_0010);
        assert_eq!(r(2, 10), 0x0001_0410);
        assert_eq!(r(8, 15), 0x1301_0000);
        assert_eq!(r(6, 0), 0);
    }
}

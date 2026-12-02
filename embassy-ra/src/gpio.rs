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
use crate::pac::pfs::regs::Pfs;

/// PSEL = `psel` with PMR = 0: the function is selected before the pin is handed over (20.6
/// note 1).
fn pfs_select_function(p: &mut Pfs, psel: u8) {
    p.set_psel(psel);
    p.set_pmr(false);
}

/// A pin about to go to a peripheral: plain (no function, analog input, IRQ input or event
/// output), input, drive `drive`, pull-up as given.
fn pfs_peripheral_setup(p: &mut Pfs, drive: Drive, pullup: bool) {
    pfs_plain_digital(p);
    p.set_pdr(false);
    p.set_dscr(drive.dscr() as u8);
    p.set_pcr(pullup);
}

/// An analog input's first step: no function, input, no pull-up (20.2, ASEL), before ASEL = 1.
fn pfs_analog_clear(p: &mut Pfs) {
    pfs_plain_digital(p);
    p.set_pdr(false);
    p.set_pcr(false);
}

/// Plain digital I/O: no peripheral function, analog input, IRQ input or event output.
fn pfs_plain_digital(p: &mut Pfs) {
    p.set_pmr(false);
    p.set_psel(0);
    p.set_asel(false);
    p.set_isel(false);
    p.set_eofr(0);
}

/// Push-pull output at `drive`, no pull-up.
fn pfs_output_drive(p: &mut Pfs, drive: Drive) {
    p.set_dscr(drive.dscr() as u8);
    p.set_ncodr(false);
    p.set_pcr(false);
}

/// The pin's reset value (20.2.5), keeping PDR, which mirrors the port's direction.
fn pfs_reset_keep_pdr(p: &mut Pfs, port: u8, pin: u8) {
    let pdr = p.pdr();
    *p = Pfs(pfs_reset_value(port, pin));
    p.set_pdr(pdr);
}

/// Port `n`'s PORT block (0–D). Ports 1–4 have the v2 layout (event registers after PCNTR3);
/// PCNTR1–3 sit at the same offsets in both, which is all a pin uses. A `match`, not a table, so
/// the compiler can make it arithmetic (the blocks are evenly spaced) instead of a load.
#[inline(always)]
fn port_block(n: u8) -> *mut () {
    match n {
        0 => pac::PORT0.as_ptr(),
        1 => pac::PORT1.as_ptr(),
        2 => pac::PORT2.as_ptr(),
        3 => pac::PORT3.as_ptr(),
        4 => pac::PORT4.as_ptr(),
        5 => pac::PORT5.as_ptr(),
        6 => pac::PORT6.as_ptr(),
        7 => pac::PORT7.as_ptr(),
        8 => pac::PORT8.as_ptr(),
        9 => pac::PORT9.as_ptr(),
        10 => pac::PORTA.as_ptr(),
        11 => pac::PORTB.as_ptr(),
        12 => pac::PORTC.as_ptr(),
        _ => pac::PORTD.as_ptr(),
    }
}

/// Read-modify-write a pin's PmnPFS: unlock PWPR (B0WI = 0, then PFSWE = 1), write, relock
/// (PFSWE = 0, then B0WI = 1), all under the HAL's cross-core lock: PWPR is one register for
/// both cores, so no other writer on either core may see it open or relock it mid-write.
fn modify_pfs(port: u8, pin: u8, f: impl FnOnce(&mut Pfs)) {
    let pwpr = pac::PFS.pwpr_s();
    let pfs = pac::PFS.pfs(port as usize * 16 + pin as usize);
    crate::shared::with_register_lock(|| {
        pwpr.write(|_| {});
        pwpr.write(|w| w.set_pfswe(true));
        pfs.modify(f);
        pwpr.write(|_| {});
        pwpr.write(|w| w.set_b0wi(true));
    });
}

pub(crate) trait SealedPin {
    fn port_pin(&self) -> (u8, u8);

    #[inline]
    fn block(&self) -> Port {
        // Safety: a PORT block; PCNTR1–3, all a pin uses, are laid out alike in v1 and v2.
        unsafe { Port::from_ptr(port_block(self.port_pin().0) as _) }
    }

    /// Route the pin to peripheral function `psel` (PmnPFS.PSEL, the manual's pin function
    /// table) and hand it to that peripheral (PMR = 1).
    #[allow(dead_code)]
    fn set_peripheral_function(&self, psel: u8) {
        let (port, pin) = self.port_pin();
        // Select the function with PMR clear, then switch PMR on.
        modify_pfs(port, pin, |p| pfs_select_function(p, psel));
        modify_pfs(port, pin, |p| p.set_pmr(true));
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
        modify_pfs(port, n, |p| pfs_peripheral_setup(p, drive, pullup));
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
        modify_pfs(port, n, pfs_analog_clear);
        modify_pfs(port, n, |p| p.set_asel(true));
        Self { pin }
    }
}

impl Drop for PeripheralPin<'_> {
    fn drop(&mut self) {
        let (port, pin) = self.pin.port_pin();
        // Take the pin from the peripheral (PMR = 0) before changing PSEL (20.6, note 1).
        modify_pfs(port, pin, |p| p.set_pmr(false));
        modify_pfs(port, pin, |p| *p = Pfs(pfs_reset_value(port, pin)));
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
        modify_pfs(port, n, pfs_plain_digital);
        let mut flex = Self { pin };
        flex.set_as_input(Pull::None);
        flex
    }

    fn set_direction(&mut self, output: bool) {
        // Through the pin's own PmnPFS.PDR, not PCNTR1: PCNTR1 also holds every other pin's
        // direction and output level on the port, and the other core may own and drive those
        // (a read-modify-write of it undoes their PCNTR3 set/reset writes).
        let (port, pin) = self.pin.port_pin();
        modify_pfs(port, pin, |p| p.set_pdr(output));
    }

    /// Make the pin an input.
    pub fn set_as_input(&mut self, pull: Pull) {
        self.set_pull(pull);
        self.set_direction(false);
    }

    /// Make the pin a push-pull output at `drive`. Set the level first to avoid a glitch.
    pub fn set_as_output(&mut self, drive: Drive) {
        let (port, pin) = self.pin.port_pin();
        modify_pfs(port, pin, |p| pfs_output_drive(p, drive));
        self.set_direction(true);
    }

    /// Set the input pull-up.
    pub fn set_pull(&mut self, pull: Pull) {
        let (port, pin) = self.pin.port_pin();
        modify_pfs(port, pin, |p| p.set_pcr(pull == Pull::Up));
    }

    /// Drive the output high.
    #[inline]
    pub fn set_high(&mut self) {
        // PCNTR3.POSR sets the output bit; no read-modify-write.
        let n = self.pin.port_pin().1 as usize;
        self.pin.block().pcntr3().write(|w| w.set_posr(n, true));
    }

    /// Drive the output low.
    #[inline]
    pub fn set_low(&mut self) {
        // PCNTR3.PORR clears the output bit.
        let n = self.pin.port_pin().1 as usize;
        self.pin.block().pcntr3().write(|w| w.set_porr(n, true));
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
        self.pin.block().pcntr1().read().podr(self.pin.port_pin().1 as usize)
    }

    /// Is the output set low?
    #[inline]
    pub fn is_set_low(&self) -> bool {
        !self.is_set_high()
    }

    /// Is the pin's input level high (PCNTR2.PIDR)?
    #[inline]
    pub fn is_high(&self) -> bool {
        self.pin.block().pcntr2().read().pidr(self.pin.port_pin().1 as usize)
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
        // PDR mirrors the port's direction; keep it as set_direction left it.
        modify_pfs(port, pin, |p| pfs_reset_keep_pdr(p, port, pin));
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
    use super::*;
    /// Each PmnPFS change the driver makes equals what the bit-mask code before the PAC
    /// conversion produced (masks written out: PDR 2, PCR 4, NCODR 6, DSCR 11:10, EOFR 13:12,
    /// ISEL 14, ASEL 15, PMR 16, PSEL 28:24), from several starting values.
    /// PCNTR1–3's per-pin field arrays (20.2.1–20.2.3): PODR n at 16 + n, PIDR n at n, POSR n at
    /// n, PORR n at 16 + n.
    #[test]
    fn pcntr_arrays() {
        use crate::pac::port_v1::regs::{Pcntr1, Pcntr2, Pcntr3};
        for n in 0..16usize {
            let mut s = Pcntr3(0);
            s.set_posr(n, true);
            assert_eq!(s.0, 1 << n);
            let mut r = Pcntr3(0);
            r.set_porr(n, true);
            assert_eq!(r.0, 1 << (16 + n));
            assert!(Pcntr1(1 << (16 + n)).podr(n));
            assert!(!Pcntr1(1 << n).podr(n));
            assert!(Pcntr2(1 << n).pidr(n));
        }
    }

    #[test]
    fn pfs_values() {
        use crate::pac::pfs::regs::Pfs;
        let run = |v: u32, f: &dyn Fn(&mut Pfs)| {
            let mut p = Pfs(v);
            f(&mut p);
            p.0
        };
        for v in [0u32, 0xFFFF_FFFF, 0x1301_0000, 0x0001_0410, 0x0000_0C14] {
            assert_eq!(
                run(v, &|p| pfs_select_function(p, 19)),
                (v & !(0x1F << 24 | 1 << 16)) | 19 << 24
            );
            for (drive, dscr) in [(Drive::Low, 0), (Drive::Middle, 1), (Drive::High, 3)] {
                for (pullup, pcr) in [(false, 0), (true, 1 << 4)] {
                    let keep = 1 << 16 | 0x1F << 24 | 1 << 15 | 1 << 14 | 0b11 << 12 | 1 << 2 | 0b11 << 10 | 1 << 4;
                    assert_eq!(
                        run(v, &|p| pfs_peripheral_setup(p, drive, pullup)),
                        (v & !keep) | dscr << 10 | pcr
                    );
                }
                assert_eq!(
                    run(v, &|p| pfs_output_drive(p, drive)),
                    (v & !(0b11 << 10 | 1 << 6 | 1 << 4)) | dscr << 10
                );
            }
            assert_eq!(
                run(v, &|p| pfs_analog_clear(p)),
                v & !(1 << 16 | 0x1F << 24 | 1 << 15 | 1 << 14 | 0b11 << 12 | 1 << 2 | 1 << 4)
            );
            assert_eq!(
                run(v, &|p| pfs_plain_digital(p)),
                v & !(1 << 16 | 0x1F << 24 | 1 << 15 | 1 << 14 | 0b11 << 12)
            );
            assert_eq!(run(v, &|p| p.set_pdr(true)), v | 1 << 2);
            assert_eq!(run(v, &|p| p.set_pdr(false)), v & !(1 << 2));
            assert_eq!(run(v, &|p| p.set_pcr(true)), v | 1 << 4);
            assert_eq!(run(v, &|p| p.set_pmr(true)), v | 1 << 16);
            assert_eq!(run(v, &|p| p.set_asel(true)), v | 1 << 15);
            for (port, pin) in [(0, 0), (2, 9), (8, 14)] {
                assert_eq!(
                    run(v, &|p| pfs_reset_keep_pdr(p, port, pin)),
                    (v & 1 << 2) | pfs_reset_value(port, pin)
                );
            }
        }
    }

    #[test]
    fn pfs_reset_values() {
        use super::pfs_reset_value as r;
        assert_eq!(r(2, 1), 0x0000_0010);
        assert_eq!(r(2, 10), 0x0001_0410);
        assert_eq!(r(8, 15), 0x1301_0000);
        assert_eq!(r(6, 0), 0);
    }
}

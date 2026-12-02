//! SDRAM through the SDRAM controller (User's Manual section 15.6), at 0x6800_0000.
//!
//! [`Sdram::new_32bit`] / [`Sdram::new_16bit`] route the pins, turn SDCLK on (BCLKA if
//! configured, see [`crate::rcc::Config::pll_1ghz_sdram`]), and run the setting procedure of
//! Fig 15.48 with register values worked out from a [`Config`] (geometry and datasheet timings)
//! at the actual SDCLK. [`Sdram::memory`] hands out the region; it borrows the handle, so nothing
//! can touch the SDRAM while access is off or in self-refresh ([`Sdram::enter_self_refresh`]).
//! The region is Normal write-back cacheable in the default memory map: DMA to or from it needs
//! the cache maintenance the `dma` module already does.

mod config;
mod pins;
pub use config::{BusWidth, Config, ConfigError, Geometry, Grade, Timing};
#[cfg(sdram_pins16)]
pub use pins::Pins16;
#[cfg(sdram_pins32)]
pub use pins::Pins32;

#[cfg(not(test))]
use crate::pac;

/// The SDRAM area's base (memory map, ch11).
pub const BASE: usize = 0x6800_0000;
/// Polls before a controller wait (initialization, mode register, self-refresh) counts as stuck.
#[cfg(not(test))]
const POLLS: u32 = 1_000_000;

/// Why the SDRAM couldn't be brought up, or a step didn't finish.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The configuration can't run at this SDCLK, or its bus width isn't the constructor's.
    Config(ConfigError),
    /// The controller didn't finish a step (named).
    Timeout(&'static str),
    /// The controller has been initialized since the last reset (by this program, before a
    /// drop, or by the one that started it): its initialization registers can be written only
    /// once per reset (15.3.17–15.3.21). A reset brings it back.
    AlreadyInitialized,
}

impl From<ConfigError> for Error {
    fn from(e: ConfigError) -> Self {
        Error::Config(e)
    }
}

/// One step of the controller's procedures: setting (Fig 15.48), self-refresh (Fig 15.49) and
/// shut-down, each a list run in order by a [`Hw`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Step {
    /// SDCLK out off (SDCKOCR.SDCKOEN = 0): the pins' functions may change only then (9.10.9).
    ClockOff,
    /// The pins to their SDRAM functions.
    RoutePins,
    /// SDCLK out on.
    ClockOn,
    /// 100 µs of stable clock before any command (datasheet, initialization).
    PowerUpWait,
    /// SDIR: the initialization precharge and refreshes (15.3.18).
    SetSdir,
    /// SDCCR: BSIZE and EXENB = 1 (Fig 15.48 initialization (2); 32-bit only, note 1).
    SetBusWidthAndEnable,
    /// SDCCR: BSIZE only (16-bit: before the mode register, 15.6.9).
    SetBusWidth,
    /// SDICR.INIRQ = 1, read back behind a DSB so the write has landed.
    StartInit,
    /// The sequence's length (INIST may not have risen yet, and INIRQ isn't retained, 15.3.17),
    /// then INIST = 0.
    WaitInit,
    /// SDCCR.EXENB = 0.
    AccessOff,
    /// EXENB reads 0 (Table 15.31 note 2).
    WaitAccessOff,
    /// SDSR all 0 (Table 15.31 note 1).
    CheckStatus,
    /// SDMOD: the mode register set command.
    SetSdmod,
    /// SDSR.MRSST back to 0.
    WaitModeRegister,
    SetSdtr,
    SetSdadr,
    SetSdrfcr,
    /// SDRFEN.RFEN = 1.
    EnableRefresh,
    /// SDCCR.EXENB = 1, read back behind a DSB (Fig 15.48 note 2).
    AccessOn,
    /// Write back and drop the whole data cache.
    CleanInvalidateCache,
    /// SDSELF.SFEN = 1.
    SelfRefreshOn,
    /// SDSELF.SFEN = 0.
    SelfRefreshOff,
    /// SDSR.SRFST back to 0: the recovery's auto-refresh done.
    WaitSelfRefreshExit,
    /// If SFEN is set (a forgotten guard): status clear, SFEN = 0, SRFST back to 0.
    LeaveSelfRefresh,
    /// SDRFEN.RFEN = 0.
    RefreshOff,
    /// RFEN reads 0: it clears once the running refresh cycle ends (15.3.16).
    WaitRefreshOff,
}

/// The setting procedure (Fig 15.48) for a bus width.
pub(crate) fn init_steps(bus: BusWidth) -> &'static [Step] {
    use Step::*;
    match bus {
        BusWidth::B32 => &[
            ClockOff,
            RoutePins,
            ClockOn,
            PowerUpWait,
            SetSdir,
            SetBusWidthAndEnable,
            StartInit,
            WaitInit,
            AccessOff,
            WaitAccessOff,
            CheckStatus,
            SetSdmod,
            WaitModeRegister,
            SetSdtr,
            SetSdadr,
            SetSdrfcr,
            EnableRefresh,
            AccessOn,
            CleanInvalidateCache,
        ],
        BusWidth::B16 => &[
            ClockOff,
            RoutePins,
            ClockOn,
            PowerUpWait,
            SetSdir,
            StartInit,
            WaitInit,
            CheckStatus,
            SetBusWidth,
            SetSdmod,
            WaitModeRegister,
            SetSdtr,
            SetSdadr,
            SetSdrfcr,
            EnableRefresh,
            AccessOn,
            CleanInvalidateCache,
        ],
    }
}

/// Self-refresh entry (Fig 15.49), dirty lines written back first: a write-back to a disabled
/// area is lost (15.3.11).
pub(crate) const ENTER_SELF_REFRESH: &[Step] = {
    use Step::*;
    &[
        CleanInvalidateCache,
        AccessOff,
        WaitAccessOff,
        CheckStatus,
        SelfRefreshOn,
    ]
};

/// Self-refresh recovery (Fig 15.49), then the lines the M85 may have fetched meanwhile dropped.
pub(crate) const EXIT_SELF_REFRESH: &[Step] = {
    use Step::*;
    &[
        CheckStatus,
        SelfRefreshOff,
        WaitSelfRefreshExit,
        AccessOn,
        CleanInvalidateCache,
    ]
};

/// Access, self-refresh, refresh and SDCLK off (Table 15.31's order), dirty lines written back
/// first.
pub(crate) const SHUT_DOWN: &[Step] = {
    use Step::*;
    &[
        CleanInvalidateCache,
        AccessOff,
        WaitAccessOff,
        LeaveSelfRefresh,
        CheckStatus,
        RefreshOff,
        WaitRefreshOff,
        ClockOff,
    ]
};

/// Runs steps: the controller, or a fake in the host tests.
pub(crate) trait Hw {
    fn step(&mut self, s: Step) -> Result<(), Error>;
}

/// `steps` in order, stopping at the first error.
fn run(hw: &mut impl Hw, steps: &[Step]) -> Result<(), Error> {
    steps.iter().try_for_each(|s| hw.step(*s))
}

/// Every one of `steps`, whatever fails; the first error.
fn run_all(hw: &mut impl Hw, steps: &[Step]) -> Result<(), Error> {
    steps.iter().fold(Ok(()), |first, s| first.and(hw.step(*s)))
}

/// The setting procedure; on failure a best-effort shut-down, and the failure returned.
pub(crate) fn bring_up_with(hw: &mut impl Hw, bus: BusWidth) -> Result<(), Error> {
    run(hw, init_steps(bus)).inspect_err(|_| {
        let _ = run_all(hw, SHUT_DOWN);
    })
}

/// Self-refresh entry; on failure access back on (the handle stays usable).
pub(crate) fn enter_self_refresh_with(hw: &mut impl Hw) -> Result<(), Error> {
    run(hw, ENTER_SELF_REFRESH).inspect_err(|_| {
        let _ = hw.step(Step::AccessOn);
    })
}

/// Whether the write-once initialization registers have been written since reset: SDIR from its
/// reset value 0x0010 (ARFC = 1; the driver writes ARFC 8), or SDMOD from 0.
pub(crate) fn programmed_since_reset(sdir: u16, sdmod: u16) -> bool {
    sdir != 0x0010 || sdmod != 0
}

/// Whether SDCLK (BCLKA, BCLK) may change now: not while the SDRAM is live (access on, or
/// auto-refresh running outside self-refresh).
#[cfg(not(test))]
pub(crate) fn may_change_sdclk() -> bool {
    let r = pac::BUS;
    crate::rcc::may_switch_bclka(
        r.sdccr().read().exenb(),
        r.sdrfen().read().rfen(),
        r.sdself().read().sfen(),
    )
}

/// Whether a BCLKA switch would be allowed now, for the hardware tests.
#[cfg(feature = "_test")]
#[doc(hidden)]
pub fn __test_may_switch_bclka() -> bool {
    may_change_sdclk()
}

/// Stop an SDRAM a previous program left live, before the clock bring-up changes SDCLK under it
/// (its contents are lost; it couldn't be adopted, being write-once per reset).
#[cfg(not(test))]
pub(crate) fn stop_left_running() {
    let _ = run_all(&mut Controller::<fn() -> HeldPins<'static>>::bare(), SHUT_DOWN);
}

#[cfg(not(test))]
fn poll(what: &'static str, done: impl Fn() -> bool) -> Result<(), Error> {
    if (0..POLLS).any(|_| done()) {
        Ok(())
    } else {
        Err(Error::Timeout(what))
    }
}

#[cfg(not(test))]
fn status_clear() -> bool {
    let s = pac::BUS.sdsr().read();
    !s.mrsst() && !s.inist() && !s.srfst()
}

/// The SDRAM controller as a [`Hw`]: the register values for the setting procedure and the pin
/// routing, when bringing up.
#[cfg(not(test))]
struct Controller<'d, F: FnOnce() -> HeldPins<'d>> {
    regs: Option<config::Registers>,
    route: Option<F>,
    held: Option<HeldPins<'d>>,
}

#[cfg(not(test))]
impl<'d, F: FnOnce() -> HeldPins<'d>> Controller<'d, F> {
    /// For the self-refresh and shut-down steps.
    fn bare() -> Self {
        Self {
            regs: None,
            route: None,
            held: None,
        }
    }

    fn regs(&self) -> &config::Registers {
        self.regs
            .as_ref()
            .expect("embassy-ra: SDRAM setting step without register values")
    }
}

#[cfg(not(test))]
fn access_on() {
    let r = pac::BUS;
    r.sdccr().modify(|w| w.set_exenb(true));
    // Fig 15.48 note 2: the read-back keeps a later SDRAM access from overtaking the write.
    let _ = r.sdccr().read();
    cortex_m::asm::dsb();
}

#[cfg(not(test))]
impl<'d, F: FnOnce() -> HeldPins<'d>> Hw for Controller<'d, F> {
    fn step(&mut self, s: Step) -> Result<(), Error> {
        let r = pac::BUS;
        match s {
            Step::ClockOff => crate::rcc::set_sdclk(false),
            Step::RoutePins => {
                if let Some(route) = self.route.take() {
                    self.held = Some(route());
                }
            }
            Step::ClockOn => crate::rcc::set_sdclk(true),
            Step::PowerUpWait => crate::ospi::delay_us(100),
            Step::SetSdir => r.sdir().write_value(self.regs().sdir),
            Step::SetBusWidthAndEnable => {
                let mut v = self.regs().sdccr;
                v.set_exenb(true);
                r.sdccr().write_value(v);
            }
            Step::SetBusWidth => r.sdccr().write_value(self.regs().sdccr),
            Step::StartInit => {
                r.sdicr().write(|w| w.set_inirq(true));
                let _ = r.sdicr().read();
                cortex_m::asm::dsb();
            }
            Step::WaitInit => {
                crate::ospi::delay_us(self.regs().init_us);
                poll("initialization", || !r.sdsr().read().inist())?;
            }
            Step::AccessOff => r.sdccr().modify(|w| w.set_exenb(false)),
            Step::WaitAccessOff => poll("access off", || !r.sdccr().read().exenb())?,
            Step::CheckStatus => poll("status", status_clear)?,
            Step::SetSdmod => r.sdmod().write_value(self.regs().sdmod),
            Step::WaitModeRegister => poll("mode register", || !r.sdsr().read().mrsst())?,
            Step::SetSdtr => r.sdtr().write_value(self.regs().sdtr),
            Step::SetSdadr => r.sdadr().write_value(self.regs().sdadr),
            Step::SetSdrfcr => r.sdrfcr().write_value(self.regs().sdrfcr),
            Step::EnableRefresh => r.sdrfen().write(|w| w.set_rfen(true)),
            Step::AccessOn => access_on(),
            Step::CleanInvalidateCache => crate::cache::clean_invalidate_all(),
            Step::SelfRefreshOn => r.sdself().write(|w| w.set_sfen(true)),
            Step::SelfRefreshOff => r.sdself().write(|_| {}),
            Step::WaitSelfRefreshExit => poll("self-refresh recovery", || !r.sdsr().read().srfst())?,
            Step::LeaveSelfRefresh => {
                if r.sdself().read().sfen() {
                    poll("status", status_clear)?;
                    r.sdself().write(|_| {});
                    poll("self-refresh recovery", || !r.sdsr().read().srfst())?;
                }
            }
            Step::RefreshOff => r.sdrfen().write(|_| {}),
            Step::WaitRefreshOff => poll("refresh off", || !r.sdrfen().read().rfen())?,
        }
        Ok(())
    }
}

/// The pins a running SDRAM holds.
#[allow(dead_code)]
enum HeldPins<'d> {
    None,
    #[cfg(sdram_pins16)]
    P16([crate::gpio::PeripheralPin<'d>; 39]),
    #[cfg(sdram_pins32)]
    P32([crate::gpio::PeripheralPin<'d>; 57]),
}

/// SDRAM, up and refreshing, at [`BASE`].
pub struct Sdram<'d> {
    size: usize,
    /// In self-refresh (access off): set by [`Self::enter_self_refresh`], cleared by the guard's
    /// drop, so a forgotten guard can't leave [`Self::memory`] faulting.
    self_refresh: bool,
    _pins: HeldPins<'d>,
    _p: core::marker::PhantomData<&'d ()>,
}

#[cfg(not(test))]
impl<'d> Sdram<'d> {
    /// Two (or one) SDRAMs on a 32-bit bus, `config.geometry.bus` = [`BusWidth::B32`]. Once per
    /// reset ([`Error::AlreadyInitialized`]).
    #[cfg(sdram_pins32)]
    pub fn new_32bit(
        peri: embassy_hal_internal::Peri<'d, crate::peripherals::SDRAM>,
        pins: Pins32<'d>,
        config: Config,
    ) -> Result<Self, Error> {
        Self::check(&config, BusWidth::B32)?;
        Self::bring_up(peri, config, || HeldPins::P32(pins.route()))
    }

    /// One SDRAM on a 16-bit bus, `config.geometry.bus` = [`BusWidth::B16`]. Once per reset
    /// ([`Error::AlreadyInitialized`]).
    #[cfg(sdram_pins16)]
    pub fn new_16bit(
        peri: embassy_hal_internal::Peri<'d, crate::peripherals::SDRAM>,
        pins: Pins16<'d>,
        config: Config,
    ) -> Result<Self, Error> {
        Self::check(&config, BusWidth::B16)?;
        Self::bring_up(peri, config, || HeldPins::P16(pins.route()))
    }

    /// The controller brought up with no pins routed, for the hardware tests on a board with no
    /// SDRAM: everything but the memory itself. Never touch [`Self::memory`] after it.
    #[cfg(feature = "_test")]
    #[doc(hidden)]
    pub fn __test_new_without_pins(
        peri: embassy_hal_internal::Peri<'d, crate::peripherals::SDRAM>,
        config: Config,
    ) -> Result<Self, Error> {
        Self::bring_up(peri, config, || HeldPins::None)
    }

    fn check(config: &Config, bus: BusWidth) -> Result<(), Error> {
        if config.geometry.bus != bus {
            return Err(Error::Config(ConfigError::Geometry));
        }
        Ok(())
    }

    fn bring_up(
        _peri: embassy_hal_internal::Peri<'d, crate::peripherals::SDRAM>,
        config: Config,
        route: impl FnOnce() -> HeldPins<'d>,
    ) -> Result<Self, Error> {
        // Nothing is claimed or routed for a configuration that can't run or a controller that
        // can't be initialized again.
        let regs = config::registers(&config, crate::rcc::sdclk())?;
        let r = pac::BUS;
        if programmed_since_reset(r.sdir().read().0, r.sdmod().read().0) {
            // raw-reg: compared whole against the reset values
            return Err(Error::AlreadyInitialized);
        }
        crate::claim::claim_or_panic(crate::claim::Resource::Peripheral(crate::peripheral_index::SDRAM));
        let mut hw = Controller {
            regs: Some(regs),
            route: Some(route),
            held: None,
        };
        if let Err(e) = bring_up_with(&mut hw, config.geometry.bus) {
            drop(hw);
            crate::claim::release_own(crate::claim::Resource::Peripheral(crate::peripheral_index::SDRAM));
            return Err(e);
        }
        Ok(Self {
            size: config.geometry.size(),
            self_refresh: false,
            _pins: hw.held.take().unwrap_or(HeldPins::None),
            _p: core::marker::PhantomData,
        })
    }
}

impl<'d> Sdram<'d> {
    /// Bytes of SDRAM at [`BASE`].
    pub fn size(&self) -> usize {
        self.size
    }

    /// The SDRAM as words, for as long as the borrow lasts (access stays on meanwhile). The
    /// borrow keeps self-refresh out while the slice lives:
    ///
    /// ```compile_fail
    /// fn f(s: &mut embassy_ra::sdram::Sdram<'_>) {
    ///     let words = s.memory();
    ///     let _sleep = s.enter_self_refresh();
    ///     words[0] = 1;
    /// }
    /// ```
    ///
    /// Panics if a [`SelfRefresh`] guard was forgotten (`mem::forget`): access is off then.
    pub fn memory(&mut self) -> &mut [u32] {
        assert!(!self.self_refresh, "embassy-ra: SDRAM memory() while in self-refresh");
        // Safety: the SDRAM area, `size` bytes, enabled while `self` lives and not in self-refresh
        // (checked above; entering it needs `&mut self` too); handed out once at a time by the
        // borrow.
        unsafe { core::slice::from_raw_parts_mut(BASE as *mut u32, self.size / 4) } // raw-reg: the SDRAM area (memory), not a register
    }
}

#[cfg(not(test))]
impl<'d> Sdram<'d> {
    /// Put the SDRAM in self-refresh (Fig 15.49): the data cache written back, access off and
    /// confirmed, status clear, SFEN. The contents survive; it comes back when the guard drops.
    /// Run from code outside SDRAM. On an error access is back on and the SDRAM usable.
    pub fn enter_self_refresh(&mut self) -> Result<SelfRefresh<'_, 'd>, Error> {
        enter_self_refresh_with(&mut Controller::<fn() -> HeldPins<'static>>::bare())?;
        self.self_refresh = true;
        Ok(SelfRefresh { sdram: self })
    }
}

/// The SDRAM in self-refresh; dropping it brings access back (Fig 15.49 recovery).
pub struct SelfRefresh<'a, 'd> {
    #[allow(dead_code)]
    sdram: &'a mut Sdram<'d>,
}

#[cfg(not(test))]
impl Drop for SelfRefresh<'_, '_> {
    fn drop(&mut self) {
        if let Err(e) = run(&mut Controller::<fn() -> HeldPins<'static>>::bare(), EXIT_SELF_REFRESH) {
            panic!("embassy-ra: SDRAM self-refresh recovery failed: {:?}", e);
        }
        self.sdram.self_refresh = false;
    }
}

#[cfg(not(test))]
impl Drop for Sdram<'_> {
    /// Access, refresh and SDCLK off (the contents are lost), the controller released. It can't
    /// be brought up again before a reset ([`Error::AlreadyInitialized`]).
    fn drop(&mut self) {
        if let Err(e) = run_all(&mut Controller::<fn() -> HeldPins<'static>>::bare(), SHUT_DOWN) {
            panic!("embassy-ra: SDRAM controller didn't stop: {:?}", e);
        }
        crate::claim::release_own(crate::claim::Resource::Peripheral(crate::peripheral_index::SDRAM));
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec::Vec;

    /// Records the steps; fails the ones in `fail`.
    struct Fake {
        log: Vec<Step>,
        fail: &'static [Step],
    }

    impl Fake {
        fn new(fail: &'static [Step]) -> Self {
            Self { log: Vec::new(), fail }
        }
    }

    impl Hw for Fake {
        fn step(&mut self, s: Step) -> Result<(), Error> {
            self.log.push(s);
            if self.fail.contains(&s) {
                Err(Error::Timeout("fake"))
            } else {
                Ok(())
            }
        }
    }

    /// Fig 15.48 in order; a 16-bit bus skips the BSIZE/EXENB pair around the initialization
    /// (note 1), whose BSIZE is then set before the mode register (15.6.9: BSIZE first). SDCLK is
    /// off while the pins are routed (9.10.9), and the cache is cleaned and invalidated once
    /// access is on (lines the M85 may have fetched from the disabled area).
    #[test]
    fn init_order() {
        use Step::*;
        assert_eq!(
            init_steps(BusWidth::B32),
            &[
                ClockOff,
                RoutePins,
                ClockOn,
                PowerUpWait,
                SetSdir,
                SetBusWidthAndEnable,
                StartInit,
                WaitInit,
                AccessOff,
                WaitAccessOff,
                CheckStatus,
                SetSdmod,
                WaitModeRegister,
                SetSdtr,
                SetSdadr,
                SetSdrfcr,
                EnableRefresh,
                AccessOn,
                CleanInvalidateCache,
            ]
        );
        assert_eq!(
            init_steps(BusWidth::B16),
            &[
                ClockOff,
                RoutePins,
                ClockOn,
                PowerUpWait,
                SetSdir,
                StartInit,
                WaitInit,
                CheckStatus,
                SetBusWidth,
                SetSdmod,
                WaitModeRegister,
                SetSdtr,
                SetSdadr,
                SetSdrfcr,
                EnableRefresh,
                AccessOn,
                CleanInvalidateCache,
            ]
        );
    }

    /// Dirty lines are written back before access goes off (a write-back to a disabled area is
    /// lost, 15.3.11), and lines fetched meanwhile are dropped once it's back on (Fig 15.49).
    #[test]
    fn cache_around_access_off() {
        use Step::*;
        assert_eq!(
            ENTER_SELF_REFRESH,
            &[
                CleanInvalidateCache,
                AccessOff,
                WaitAccessOff,
                CheckStatus,
                SelfRefreshOn
            ]
        );
        assert_eq!(
            EXIT_SELF_REFRESH,
            &[
                CheckStatus,
                SelfRefreshOff,
                WaitSelfRefreshExit,
                AccessOn,
                CleanInvalidateCache
            ]
        );
        assert_eq!(
            SHUT_DOWN,
            &[
                CleanInvalidateCache,
                AccessOff,
                WaitAccessOff,
                LeaveSelfRefresh,
                CheckStatus,
                RefreshOff,
                WaitRefreshOff,
                ClockOff,
            ]
        );
    }

    /// A self-refresh entry that fails after access went off turns access back on: the handle
    /// lives on, and `memory()` must not touch a disabled area.
    #[test]
    fn failed_self_refresh_entry_restores_access() {
        for fail in [&[Step::WaitAccessOff][..], &[Step::CheckStatus], &[Step::SelfRefreshOn]] {
            let mut hw = Fake::new(std::boxed::Box::leak(fail.into()));
            assert_eq!(enter_self_refresh_with(&mut hw), Err(Error::Timeout("fake")));
            assert_eq!(hw.log.last(), Some(&Step::AccessOn), "{fail:?}");
        }
        let mut hw = Fake::new(&[]);
        assert_eq!(enter_self_refresh_with(&mut hw), Ok(()));
        assert_eq!(hw.log, ENTER_SELF_REFRESH);
    }

    /// A bring-up that fails returns its error after a best-effort shut-down, even when the
    /// shut-down fails too: no panic.
    #[test]
    fn failed_bring_up_returns_the_error() {
        let mut hw = Fake::new(&[Step::WaitInit, Step::WaitRefreshOff]);
        assert_eq!(bring_up_with(&mut hw, BusWidth::B32), Err(Error::Timeout("fake")));
        let at = hw.log.iter().position(|s| *s == Step::WaitInit).unwrap();
        assert_eq!(&hw.log[at + 1..], SHUT_DOWN);
    }

    /// The initialization registers are write-once per reset (15.3.17–15.3.21): SDIR (reset
    /// 0x0010, ARFC 1) or SDMOD (reset 0) changed means they've been written.
    #[test]
    fn write_once_registers() {
        assert!(!programmed_since_reset(0x0010, 0));
        assert!(programmed_since_reset(0x0085, 0));
        assert!(programmed_since_reset(0x0010, 0x20));
    }

    /// A forgotten self-refresh guard leaves access off: `memory()` panics rather than fault.
    #[test]
    #[should_panic(expected = "self-refresh")]
    fn no_memory_in_self_refresh() {
        let mut s = Sdram {
            size: 1 << 20,
            self_refresh: true,
            _pins: HeldPins::None,
            _p: core::marker::PhantomData,
        };
        let _ = s.memory();
    }
}

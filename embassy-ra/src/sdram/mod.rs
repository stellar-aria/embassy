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

use crate::pac;

/// The SDRAM area's base (memory map, ch11).
pub const BASE: usize = 0x6800_0000;
/// Polls before a controller wait (initialization, mode register, self-refresh) counts as stuck.
const POLLS: u32 = 1_000_000;

/// Why the SDRAM couldn't be brought up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The configuration can't run at this SDCLK, or its bus width isn't the constructor's.
    Config(ConfigError),
    /// The controller didn't finish a step (named).
    Timeout(&'static str),
}

impl From<ConfigError> for Error {
    fn from(e: ConfigError) -> Self {
        Error::Config(e)
    }
}

/// One step of the setting procedure (Fig 15.48), for [`init_steps`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Step {
    /// Whatever a previous program left: access off (confirmed), self-refresh off, auto-refresh
    /// off (it ends with the current refresh cycle, 15.3.16), so the registers may be written
    /// (Table 15.31).
    Quiesce,
    /// SDCLK out (SDCKOCR.SDCKOEN).
    ClockOn,
    /// 100 µs of stable clock before any command (datasheet, initialization).
    PowerUpWait,
    /// SDIR: the initialization precharge and refreshes (15.3.18).
    SetSdir,
    /// SDCCR: BSIZE and EXENB = 1 (Fig 15.48 initialization (2); 32-bit only, note 1).
    SetBusWidthAndEnable,
    /// SDCCR: BSIZE only (16-bit: before the mode register, 15.6.9).
    SetBusWidth,
    /// SDICR.INIRQ = 1.
    StartInit,
    /// INIRQ (and SDSR.INIST) back to 0.
    WaitInit,
    /// SDCCR.EXENB = 0 (32-bit only, note 1).
    DisableAccess,
    /// SDSR all 0.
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
    /// SDCCR.EXENB = 1, read back behind a DSB (note 2).
    EnableAccess,
}

/// The setting procedure (Fig 15.48) for a bus width.
pub(crate) fn init_steps(bus: BusWidth) -> &'static [Step] {
    use Step::*;
    match bus {
        BusWidth::B32 => &[
            Quiesce,
            ClockOn,
            PowerUpWait,
            SetSdir,
            SetBusWidthAndEnable,
            StartInit,
            WaitInit,
            DisableAccess,
            CheckStatus,
            SetSdmod,
            WaitModeRegister,
            SetSdtr,
            SetSdadr,
            SetSdrfcr,
            EnableRefresh,
            EnableAccess,
        ],
        BusWidth::B16 => &[
            Quiesce,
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
            EnableAccess,
        ],
    }
}

/// Whether SDRAM access is on (SDCCR.EXENB): BCLKA mustn't be switched then (9.2.62).
pub(crate) fn sdram_enabled() -> bool {
    pac::BUS.sdccr().read().exenb()
}

/// Whether a BCLKA switch would be allowed now, for the hardware tests.
#[cfg(feature = "_test")]
#[doc(hidden)]
pub fn __test_may_switch_bclka() -> bool {
    crate::rcc::__may_switch_bclka(sdram_enabled())
}

fn poll(what: &'static str, done: impl Fn() -> bool) -> Result<(), Error> {
    if (0..POLLS).any(|_| done()) {
        Ok(())
    } else {
        Err(Error::Timeout(what))
    }
}

fn status_clear() -> bool {
    let s = pac::BUS.sdsr().read();
    !s.mrsst() && !s.inist() && !s.srfst()
}

/// Run `steps` with `regs` (Fig 15.48).
#[cfg(not(test))]
fn run(steps: &[Step], regs: &config::Registers) -> Result<(), Error> {
    let r = pac::BUS;
    for step in steps {
        match step {
            Step::Quiesce => quiesce()?,
            Step::ClockOn => crate::rcc::set_sdclk(true),
            Step::PowerUpWait => crate::ospi::delay_us(100),
            Step::SetSdir => r.sdir().write_value(regs.sdir),
            Step::SetBusWidthAndEnable => {
                let mut v = regs.sdccr;
                v.set_exenb(true);
                r.sdccr().write_value(v);
            }
            Step::SetBusWidth => r.sdccr().write_value(regs.sdccr),
            Step::StartInit => r.sdicr().write(|w| w.set_inirq(true)),
            Step::WaitInit => poll("initialization", || {
                !r.sdicr().read().inirq() && !r.sdsr().read().inist()
            })?,
            Step::DisableAccess => {
                r.sdccr().write_value(regs.sdccr);
                poll("access off", || !r.sdccr().read().exenb())?;
            }
            Step::CheckStatus => poll("status", status_clear)?,
            Step::SetSdmod => r.sdmod().write_value(regs.sdmod),
            Step::WaitModeRegister => poll("mode register", || !r.sdsr().read().mrsst())?,
            Step::SetSdtr => r.sdtr().write_value(regs.sdtr),
            Step::SetSdadr => r.sdadr().write_value(regs.sdadr),
            Step::SetSdrfcr => r.sdrfcr().write_value(regs.sdrfcr),
            Step::EnableRefresh => r.sdrfen().write(|w| w.set_rfen(true)),
            Step::EnableAccess => {
                let mut v = regs.sdccr;
                v.set_exenb(true);
                r.sdccr().write_value(v);
                // Note 2: the read-back may not pass a later SDRAM access on the M85.
                let _ = r.sdccr().read();
                cortex_m::asm::dsb();
            }
        }
    }
    Ok(())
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
    _pins: HeldPins<'d>,
    _p: core::marker::PhantomData<&'d ()>,
}

#[cfg(not(test))]
impl<'d> Sdram<'d> {
    /// Two (or one) SDRAMs on a 32-bit bus, `config.geometry.bus` = [`BusWidth::B32`].
    #[cfg(sdram_pins32)]
    pub fn new_32bit(
        peri: embassy_hal_internal::Peri<'d, crate::peripherals::SDRAM>,
        pins: Pins32<'d>,
        config: Config,
    ) -> Result<Self, Error> {
        Self::check(&config, BusWidth::B32)?;
        Self::bring_up(peri, config, |_| HeldPins::P32(pins.route()))
    }

    /// One SDRAM on a 16-bit bus, `config.geometry.bus` = [`BusWidth::B16`].
    #[cfg(sdram_pins16)]
    pub fn new_16bit(
        peri: embassy_hal_internal::Peri<'d, crate::peripherals::SDRAM>,
        pins: Pins16<'d>,
        config: Config,
    ) -> Result<Self, Error> {
        Self::check(&config, BusWidth::B16)?;
        Self::bring_up(peri, config, |_| HeldPins::P16(pins.route()))
    }

    /// The controller brought up with no pins routed, for the hardware tests on a board with no
    /// SDRAM: everything but the memory itself. Never touch [`Self::memory`] after it.
    #[cfg(feature = "_test")]
    #[doc(hidden)]
    pub fn __test_new_without_pins(
        peri: embassy_hal_internal::Peri<'d, crate::peripherals::SDRAM>,
        config: Config,
    ) -> Result<Self, Error> {
        Self::bring_up(peri, config, |_| HeldPins::None)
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
        pins: impl FnOnce(()) -> HeldPins<'d>,
    ) -> Result<Self, Error> {
        // The values first: nothing is claimed or routed for a configuration that can't run.
        let regs = config::registers(&config, crate::rcc::sdclk())?;
        crate::claim::claim_or_panic(crate::claim::Resource::Peripheral(crate::peripheral_index::SDRAM));
        let held = pins(());
        if let Err(e) = run(init_steps(config.geometry.bus), &regs) {
            shut_down();
            crate::claim::release_own(crate::claim::Resource::Peripheral(crate::peripheral_index::SDRAM));
            return Err(e);
        }
        Ok(Self {
            size: config.geometry.size(),
            _pins: held,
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
    pub fn memory(&mut self) -> &mut [u32] {
        // Safety: the SDRAM area, `size` bytes, enabled while `self` lives and not in self-refresh
        // (that needs `&mut self` too); handed out once at a time by the borrow.
        unsafe { core::slice::from_raw_parts_mut(BASE as *mut u32, self.size / 4) } // raw-reg: the SDRAM area (memory), not a register
    }

    /// Put the SDRAM in self-refresh (Fig 15.49): access off and confirmed, status clear, SFEN.
    /// The contents survive; it comes back when the guard drops. Run from code outside SDRAM.
    pub fn enter_self_refresh(&mut self) -> Result<SelfRefresh<'_, 'd>, Error> {
        let r = pac::BUS;
        r.sdccr().modify(|w| w.set_exenb(false));
        poll("access off", || !r.sdccr().read().exenb())?;
        poll("status", status_clear)?;
        r.sdself().write(|w| w.set_sfen(true));
        Ok(SelfRefresh { _sdram: self })
    }
}

/// The SDRAM in self-refresh; dropping it brings access back (Fig 15.49 recovery).
pub struct SelfRefresh<'a, 'd> {
    _sdram: &'a mut Sdram<'d>,
}

impl Drop for SelfRefresh<'_, '_> {
    fn drop(&mut self) {
        let r = pac::BUS;
        // Recovery: status clear, SFEN = 0, the recovery through (SRFST), then access.
        if poll("status", status_clear).is_err() {
            panic!("embassy-ra: SDRAM status didn't clear before self-refresh recovery");
        }
        r.sdself().write(|_| {});
        if poll("self-refresh recovery", || !r.sdsr().read().srfst()).is_err() {
            panic!("embassy-ra: SDRAM didn't recover from self-refresh");
        }
        r.sdccr().modify(|w| w.set_exenb(true));
        let _ = r.sdccr().read();
        cortex_m::asm::dsb();
    }
}

/// Access off (confirmed), self-refresh off, auto-refresh off once its cycle ends (Table 15.31,
/// 15.3.16), so the controller's registers may be written.
#[cfg(not(test))]
fn quiesce() -> Result<(), Error> {
    let r = pac::BUS;
    r.sdccr().modify(|w| w.set_exenb(false));
    poll("access off", || !r.sdccr().read().exenb())?;
    if r.sdself().read().sfen() {
        poll("status", status_clear)?;
        r.sdself().write(|_| {});
    }
    poll("status", status_clear)?;
    r.sdrfen().write(|_| {});
    poll("refresh off", || !r.sdrfen().read().rfen())
}

/// Access, refresh and SDCLK off.
#[cfg(not(test))]
fn shut_down() {
    if quiesce().is_err() {
        panic!("embassy-ra: SDRAM controller didn't stop");
    }
    crate::rcc::set_sdclk(false);
}

#[cfg(not(test))]
impl Drop for Sdram<'_> {
    /// Access, refresh and SDCLK off (the contents are lost), the controller released.
    fn drop(&mut self) {
        shut_down();
        crate::claim::release_own(crate::claim::Resource::Peripheral(crate::peripheral_index::SDRAM));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Fig 15.48 in order; a 16-bit bus skips the BSIZE/EXENB pair around the initialization
    /// (note 1), whose BSIZE is then set before the mode register (15.6.9: BSIZE first).
    #[test]
    fn init_order() {
        use Step::*;
        assert_eq!(
            init_steps(BusWidth::B32),
            &[
                Quiesce,
                ClockOn,
                PowerUpWait,
                SetSdir,
                SetBusWidthAndEnable,
                StartInit,
                WaitInit,
                DisableAccess,
                CheckStatus,
                SetSdmod,
                WaitModeRegister,
                SetSdtr,
                SetSdadr,
                SetSdrfcr,
                EnableRefresh,
                EnableAccess,
            ]
        );
        assert_eq!(
            init_steps(BusWidth::B16),
            &[
                Quiesce,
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
                EnableAccess,
            ]
        );
    }
}

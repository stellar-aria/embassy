//! The 16-bit A/D converter, ADC16H (User's Manual section 53), in SAR mode: 12-bit conversions.
//!
//! `ADC_B` holds both converter units, ADC0 and ADC1. Analog inputs AN000–AN005, AN012 and AN014
//! are unit 0's, AN006–AN011, AN013 and AN015 unit 1's, and AN016–AN022 and the internal
//! channels (temperature sensor, internal reference) either's (Tables 53.4, 53.5). A read picks
//! the unit its channels need.
//!
//! ADCLK is PCLKA divided down to at most 50 MHz (25–60 MHz allowed, Table 62.91); the
//! conversion and sampling times follow from it.

use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::Poll;

use embassy_hal_internal::Peri;
use embassy_hal_internal::drop::OnDrop;
use embassy_sync::waitqueue::AtomicWaker;

use crate::claim::Resource;
use crate::gpio::PeripheralPin;
use crate::icu::{self, Event};
use crate::interrupt::typelevel::{Binding, Handler, Interrupt};
use crate::mode::{Async, Blocking, Mode};
use crate::pac;
use crate::time::Hertz;

/// An ADC error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The channels of one scan need both units (a scan runs on one, 53.3.6).
    UnitMismatch,
    /// More than 8 channels in one scan (SAR mode's limit, 53.3.6).
    TooManyChannels,
    /// The same input twice in one scan: each input has one data register, so the earlier
    /// result would be lost (53.3.5).
    Duplicate,
    /// The converter reported an error for the scan (ADERSR): the result is not guaranteed. (An
    /// input beyond VREFL or VREFH is not an error: it reads 0 or 4095, 53.7.2.)
    Conversion,
}

/// A converter unit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Unit {
    Adc0,
    Adc1,
}

/// The temperature the factory calibration value TSCDR was measured at (55.2.2): 105 °C for
/// parts with a junction temperature limit of 95 or 105 °C (part numbers with L or D after the
/// memory size, such as the EK-RA8M2's R7KA8M2JF**L**CAC), 125 °C for E parts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CalPoint {
    C105,
    C125,
}

impl CalPoint {
    fn celsius(self) -> f32 {
        match self {
            CalPoint::C105 => 105.0,
            CalPoint::C125 => 125.0,
        }
    }
}

/// Something to convert: an analog input (from [`AnalogPin::channel`]), the temperature sensor
/// (from [`Temperature::channel`]), or the internal reference. It borrows what makes it valid,
/// so it can't outlive the pin or the running sensor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Channel<'a> {
    /// ADCHCRn.CNVCS (53.2.3.1).
    cnvcs: u8,
    _borrow: PhantomData<&'a ()>,
}

// Conversion channels (ADCHCRn.CNVCS, 53.2.3.1).
const CH_DIAG0: u8 = 0x60;
const CH_DIAG1: u8 = 0x61;
const CH_TEMPERATURE: u8 = 0x64;
const CH_VREF: u8 = 0x65;

impl<'a> Channel<'a> {
    const fn new(cnvcs: u8) -> Self {
        Self {
            cnvcs,
            _borrow: PhantomData,
        }
    }

    /// The internal reference voltage, 0.77–0.84 V (Table 62.104).
    pub const fn vref() -> Self {
        Self::new(CH_VREF)
    }

    /// A unit's self-diagnosis voltage.
    pub(crate) const fn self_diagnosis(unit: Unit) -> Self {
        Self::new(match unit {
            Unit::Adc0 => CH_DIAG0,
            Unit::Adc1 => CH_DIAG1,
        })
    }
}

/// Which units can convert channel `cnvcs`: (unit 0, unit 1) (Tables 53.4, 53.5).
pub(crate) fn units(cnvcs: u8) -> (bool, bool) {
    match cnvcs {
        0..=5 | 12 | 14 | CH_DIAG0 => (true, false),
        6..=11 | 13 | 15 | CH_DIAG1 => (false, true),
        _ => (true, true),
    }
}

/// Check one scan of `cnvcs` before anything is written: at most 8 channels (53.3.6), no input
/// twice (53.3.5), and all on one unit; the unit.
pub(crate) fn check_scan(cnvcs: &[u8]) -> Result<Unit, Error> {
    if cnvcs.len() > MAX_SCAN {
        return Err(Error::TooManyChannels);
    }
    if cnvcs.iter().enumerate().any(|(i, c)| cnvcs[..i].contains(c)) {
        return Err(Error::Duplicate);
    }
    unit_for_scan(cnvcs)
}

/// The unit for one scan of `cnvcs`: unit 0 unless a channel needs unit 1.
pub(crate) fn unit_for_scan(cnvcs: &[u8]) -> Result<Unit, Error> {
    let (mut u0, mut u1) = (true, true);
    for &c in cnvcs {
        let (a, b) = units(c);
        u0 &= a;
        u1 &= b;
    }
    match (u0, u1) {
        (true, _) => Ok(Unit::Adc0),
        (false, true) => Ok(Unit::Adc1),
        (false, false) => Err(Error::UnitMismatch),
    }
}

/// The ADCLK divisor (1–5) for `pclka` and the ADCLK it gives: the smallest with ADCLK ≤ 50 MHz
/// (the typical rate), which must also be ≥ 25 MHz (Table 62.91); else `Err(pclka)`.
pub(crate) fn adclk_for(pclka: Hertz) -> Result<(u8, Hertz), Hertz> {
    (1..=5u8)
        .map(|d| (d, Hertz(pclka.0 / d as u32)))
        .find(|(_, f)| f.0 <= 50_000_000)
        .filter(|(_, f)| f.0 >= 25_000_000)
        .ok_or(pclka)
}

/// Conversion timing in ADCLK states (Table 62.91, normal mode, AVCC 2.7–3.63 V).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Timing {
    /// Successive approximation time (ADCNVSTR.CSTn): 100–200 ns.
    pub cst: u8,
    /// Sampling state tables 0–3 (ADSSTR0–3): high-speed channels and self-diagnosis, middle-speed
    /// (AN012–AN015), low-speed (AN016–AN022), internal (temperature, reference: 4.15 µs).
    pub sst: [u16; 4],
    /// Self-calibration sampling and successive approximation (ADCALSTCR).
    pub cal_sst: u16,
    pub cal_cst: u8,
}

/// Sampling state tables of [`Timing::sst`].
pub(crate) const SST_HIGH: u8 = 0;
pub(crate) const SST_MIDDLE: u8 = 1;
pub(crate) const SST_LOW: u8 = 2;
pub(crate) const SST_INTERNAL: u8 = 3;

/// ADSSTR0 and ADSSTR1 for sampling state tables 0–3: each register holds two tables, the even
/// one in bits 9:0 and the odd one in bits 25:16 (53.2.4.2–3).
pub(crate) fn sst_registers(sst: &[u16; 4]) -> [u32; 2] {
    [
        sst[0] as u32 | (sst[1] as u32) << 16,
        sst[2] as u32 | (sst[3] as u32) << 16,
    ]
}

pub(crate) fn timing(adclk: Hertz) -> Timing {
    let f = adclk.0 as u64;
    // States covering at least `ns` nanoseconds.
    let states = |ns: u64| (ns * f).div_ceil(1_000_000_000);
    let cst = states(100).max(3);
    // High-speed: 1 tADcyc + 40 ns, and 1 tADcyc + 1.6 tCmp when tCmp > 100 ns (note 1), so
    // 1 + max(40 ns in states, 1.6 × CST).
    let cmp_long = cst * 1_000_000_000 > 100 * f;
    let high = 1 + states(40).max(if cmp_long { (cst * 16).div_ceil(10) } else { 0 });
    let s = |v: u64| v.max(2) as u16;
    Timing {
        cst: cst as u8,
        sst: [s(high), s(states(180)), s(states(400)), s(states(4150))],
        cal_sst: s(high),
        cal_cst: cst as u8,
    }
}

/// A data register's result (ADDRn/ADEXDRn: DATA 15:0) and its ERR flag (bit 31), which is set
/// by a converter error or by an overflow (53.5.12); [`Adc`] tells them apart with ADERSR.
pub(crate) fn data_word(raw: u32) -> (u16, bool) {
    (raw as u16, raw & (1 << 31) != 0)
}

/// A scan's outcome from its results' ERR flags and the unit's error flag: ERR without a converter
/// error is an overflow (the input past a rail, the data clamped), which is a valid reading.
pub(crate) fn scan_result(any_err: bool, unit_error: bool) -> Result<(), Error> {
    if any_err && unit_error {
        Err(Error::Conversion)
    } else {
        Ok(())
    }
}

/// The die temperature for a 12-bit temperature sensor reading `code`, from the factory values
/// CAL−40 (TSCDR2) and CAL at `high` (TSCDR) (55.3.1, two-point line). The calibration was
/// measured at AVCC0 = VREFH0 = 3.3 V.
pub fn celsius(code: u16, cal_m40: u16, cal_high: u16, high: CalPoint) -> f32 {
    let span = cal_high as f32 - cal_m40 as f32;
    -40.0 + (code as f32 - cal_m40 as f32) * (high.celsius() + 40.0) / span
}

// Registers (53.2): MSTPCRD bits (11.2), ADCLKCR, ADSTOPR, ADSR, ADCHCRn, ADDOPCRCn, TSCR (55.2.1).
const MSTPD_ADC: u32 = 1 << 21;
const MSTPD_TSN: u32 = 1 << 22;
const ADCLKCR_PCLKA: u32 = 0b10;
const ADSTOPR_BOTH: u32 = 1 | 1 << 8;
const ADCHCR_AINMD: u32 = 1 << 15;
const ADDOPCRC_12BIT: u32 = 0b10 << 16;
const ADDOPCRC_UNSIGNED: u32 = 1 << 20;
const TSCR_TSOE: u8 = 1 << 4;
const TSCR_TSEN: u8 = 1 << 7;
/// TEMPRCR.TSNKEEP (6.2.9), TEMPRLR.LOCK (6.2.10), PRCR key and PRC5 (19.2.1).
const TEMPRCR_TSNKEEP: u8 = 1 << 3;
const PRCR_KEY: u16 = 0xA5 << 8;
const PRCR_PRC5: u16 = 1 << 5;
/// TSCDR (CAL105/CAL125) and TSCDR2 (CAL−40), in the TSD area (55.2.2, 55.2.3).
const TSCDR: *const u32 = 0x02C1_EDA0 as *const u32; // raw-reg: flash-resident calibration data, not a register
const TSCDR2: *const u32 = 0x02C1_EDA4 as *const u32; // raw-reg: flash-resident calibration data, not a register
/// Polls before a wait on the converter (clock, calibration, scan) is declared stuck.
const POLLS: u32 = 10_000_000;
/// Virtual channels a SAR scan can hold (53.3.6), and the ones this driver uses (0..8).
const MAX_SCAN: usize = 8;

/// ADC configuration. Nothing to choose yet: SAR mode, 12-bit results, ADCLK from PCLKA.
#[derive(Clone, Copy, Debug, Default)]
#[non_exhaustive]
pub struct Config {}

/// A self-diagnosis voltage (53.3.11.2, Tables 53.19/53.20).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Diag {
    /// Mode 1: 0 V differential, ideally 0x0000.
    Zero,
    /// Mode 2: −full scale, ideally 0x8000 (−32768).
    NegativeFull,
    /// Mode 3: +full scale, ideally 0x7FFF (32767).
    PositiveFull,
}

impl Diag {
    /// ADSGDCRn.DIAGVAL.
    fn diagval(self) -> u32 {
        match self {
            Diag::Zero => 0b100,
            Diag::NegativeFull => 0b101,
            Diag::PositiveFull => 0b110,
        }
    }
}

/// The sampling state table for a channel (see [`Timing::sst`]).
fn sst_table(cnvcs: u8) -> u8 {
    match cnvcs {
        0..=11 | CH_DIAG0 | CH_DIAG1 => SST_HIGH,
        12..=15 => SST_MIDDLE,
        16..=22 => SST_LOW,
        _ => SST_INTERNAL,
    }
}

#[cfg(not(test))]
fn pclka() -> Hertz {
    crate::rcc::clocks().pclka
}
#[cfg(test)]
fn pclka() -> Hertz {
    unreachable!("host tests construct no ADC")
}

/// Busy-wait at least `us` microseconds at this core's clock.
#[cfg(not(test))]
fn delay_us(us: u32) {
    let c = crate::rcc::clocks();
    let hz = match crate::cpu::Core::current() {
        crate::cpu::Core::Cpu0 => c.cpu0,
        crate::cpu::Core::Cpu1 => c.cpu1,
    };
    cortex_m::asm::delay((hz.0 / 1_000_000).saturating_mul(us));
}
#[cfg(test)]
fn delay_us(_us: u32) {}

/// Poll until `done`; panics naming `what` after [`POLLS`] polls.
fn wait(what: &str, done: impl Fn() -> bool) {
    if !(0..POLLS).any(|_| done()) {
        panic!("embassy-ra: ADC {} timed out", what);
    }
}

/// Scan group 0's scan-end event, ADC_ADI0 (Table 14.5).
const EVENT_ADI0: Event = Event(0x34D);

static WAKER: AtomicWaker = AtomicWaker::new();

/// Handler for scan group 0's scan end (`ADC_ADI0`), for [`Adc::new`].
pub struct InterruptHandler;

impl<T: Interrupt> Handler<T> for InterruptHandler {
    unsafe fn on_interrupt() {
        icu::clear(T::IRQ);
        WAKER.wake();
    }
}

/// The A/D converter (both units).
pub struct Adc<'d, M: Mode> {
    /// Async mode's slot for `ADC_ADI0`.
    slot: Option<crate::pac::Interrupt>,
    _mode: PhantomData<(&'d (), M)>,
}

impl<'d> Adc<'d, Blocking> {
    /// Start the converter: ADCLK from PCLKA, SAR single-scan mode, the conversion timing for that
    /// ADCLK, and self-calibration of unit 0 then unit 1 (53.8.1, Table 53.17).
    ///
    /// Panics if PCLKA can't give an ADCLK of 25–50 MHz, if calibration fails, or if the other core
    /// holds the converter.
    pub fn new_blocking(_peri: Peri<'d, crate::peripherals::ADC_B>, config: Config) -> Self {
        Self::new_inner(config)
    }
}

impl<'d, M: Mode> Adc<'d, M> {
    fn new_inner(_config: Config) -> Self {
        crate::claim::claim_or_panic(Resource::Peripheral(crate::peripheral_index::ADC_B));
        crate::shared::modify_mstp(crate::shared::MstpReg::D, |v| v & !MSTPD_ADC);
        let r = pac::ADC_B;
        let pclka = pclka();
        let (div, adclk) =
            adclk_for(pclka).unwrap_or_else(|p| panic!("embassy-ra: PCLKA {} can't give ADCLK 25-50 MHz", p.0));
        // ADCLK changes with its supply off (53.8.2).
        r.adclkenr().write_value(pac::adc::regs::Adclkenr(0));
        wait("clock stop", || r.adclksr().read().0 & 1 == 0);
        r.adclkcr()
            .write_value(pac::adc::regs::Adclkcr(ADCLKCR_PCLKA | (div as u32 - 1) << 16));
        r.adclkenr().write_value(pac::adc::regs::Adclkenr(1));
        wait("clock start", || r.adclksr().read().0 & 1 == 1);

        // SAR mode, single scan, both units; software start only, no interrupts, no channels.
        r.admdr().write_value(pac::adc::regs::Admdr(0));
        r.adtrgenr().write_value(pac::adc::regs::Adtrgenr(0));
        r.adintcr().write_value(pac::adc::regs::Adintcr(0));
        r.adsger().write_value(pac::adc::regs::Adsger(0));
        for n in 0..33 {
            r.adchcr(n).write_value(pac::adc::regs::Adchcr(0));
        }
        let t = timing(adclk);
        r.adcnvstr()
            .write_value(pac::adc::regs::Adcnvstr(t.cst as u32 | (t.cst as u32) << 8));
        let [s01, s23] = sst_registers(&t.sst);
        r.adsstr0().write_value(pac::adc::regs::Adsstr0(s01));
        r.adsstr1().write_value(pac::adc::regs::Adsstr1(s23));
        r.adcalstcr()
            .write_value(pac::adc::regs::Adcalstcr(t.cal_sst as u32 | (t.cal_cst as u32) << 16));
        // A/D start-up time (Table 62.91), then calibration, one unit at a time, error and overflow
        // flags cleared first (Table 53.17 step 4; they survive a module stop).
        delay_us(2);
        clear_error_flags();
        for unit in [Unit::Adc0, Unit::Adc1] {
            calibrate(unit);
        }
        Self {
            slot: None,
            _mode: PhantomData,
        }
    }

    /// Program scan group 0 with `chs` (as virtual channels 0..) on the unit they need, and start
    /// it. `diag` makes it a self-diagnosis scan (16-bit signed differential results).
    fn start(&mut self, chs: &[Channel<'_>], diag: Option<Diag>) -> Result<Unit, Error> {
        if chs.len() > MAX_SCAN {
            return Err(Error::TooManyChannels);
        }
        let mut cn = [0u8; MAX_SCAN];
        for (c, ch) in cn.iter_mut().zip(chs) {
            *c = ch.cnvcs;
        }
        let unit = check_scan(&cn[..chs.len()])?;
        let r = pac::ADC_B;
        // ADERSR and the overflow flags then report this scan only.
        clear_error_flags();
        for n in 0..MAX_SCAN {
            let Some(ch) = chs.get(n) else {
                r.adchcr(n).write_value(pac::adc::regs::Adchcr(0));
                continue;
            };
            let diag_ch = matches!(ch.cnvcs, CH_DIAG0 | CH_DIAG1);
            // Scan group 0 (SGSEL = 1), the channel, its sampling table.
            let ainmd = if diag_ch { ADCHCR_AINMD } else { 0 };
            r.adchcr(n).write_value(pac::adc::regs::Adchcr(
                1 | (ch.cnvcs as u32) << 8 | ainmd | (sst_table(ch.cnvcs) as u32) << 16,
            ));
            r.addopcra(n).write_value(pac::adc::regs::Addopcra(0));
            r.addopcrb(n).write_value(pac::adc::regs::Addopcrb(0));
            // 12-bit unsigned; self-diagnosis 16-bit signed (Tables 53.19/53.20).
            let fmt = if diag_ch { 0 } else { ADDOPCRC_12BIT | ADDOPCRC_UNSIGNED };
            r.addopcrc(n).write_value(pac::adc::regs::Addopcrc(fmt));
        }
        let vref = chs.iter().any(|c| c.cnvcs == CH_VREF) as u32;
        r.adrefcr().write_value(pac::adc::regs::Adrefcr(vref));
        r.adsgcr0().write_value(pac::adc::regs::Adsgcr0(unit as u32));
        r.adsgdcr(0)
            .write_value(pac::adc::regs::Adsgdcr(diag.map_or(0, |d| d.diagval())));
        r.adsger().write_value(pac::adc::regs::Adsger(1));
        r.adscanendscr().write_value(pac::adc::regs::Adscanendscr(1));
        r.adstr(0).write_value(pac::adc::regs::Adstr(1));
        Ok(unit)
    }

    /// After the scan on `unit`: each channel's result, in order. A result flagged ERR is an
    /// error only if the unit reported a converter error (ADERSR); otherwise the flag is an
    /// overflow (the input was beyond VREFL/VREFH) and the data is clamped to 0 or full scale
    /// (53.5.12, 53.7.2).
    fn finish(&mut self, unit: Unit, chs: &[Channel<'_>], out: &mut [u16]) -> Result<(), Error> {
        let r = pac::ADC_B;
        r.adscanendscr().write_value(pac::adc::regs::Adscanendscr(1));
        r.adrefcr().write_value(pac::adc::regs::Adrefcr(0));
        let mut flagged = false;
        for (o, ch) in out.iter_mut().zip(chs) {
            let raw = if ch.cnvcs < CH_DIAG0 {
                r.addr(ch.cnvcs as usize).read().0
            } else {
                r.adexdr((ch.cnvcs - CH_DIAG0) as usize).read().0
            };
            let (v, err) = data_word(raw);
            *o = v;
            flagged |= err;
        }
        scan_result(flagged, r.adersr().read().0 & (1 << unit as u32) != 0)
    }

    fn blocking_scan(&mut self, chs: &[Channel<'_>], out: &mut [u16], diag: Option<Diag>) -> Result<(), Error> {
        let unit = self.start(chs, diag)?;
        wait("scan", || pac::ADC_B.adscanendsr().read().0 & 1 != 0);
        self.finish(unit, chs, out)
    }

    /// Convert one channel: a 12-bit result (0–4095 for VREFL–VREFH).
    pub fn blocking_read(&mut self, ch: Channel<'_>) -> Result<u16, Error> {
        let mut out = [0];
        self.blocking_scan(&[ch], &mut out, None)?;
        Ok(out[0])
    }

    /// Convert up to 8 channels in one scan, into `out` in the same order. All must be
    /// convertible by one unit, and none twice. Panics if the lengths differ.
    pub fn blocking_read_many(&mut self, chs: &[Channel<'_>], out: &mut [u16]) -> Result<(), Error> {
        assert_eq!(chs.len(), out.len(), "embassy-ra: ADC read_many lengths differ");
        if chs.is_empty() {
            return Ok(());
        }
        self.blocking_scan(chs, out, None)
    }

    /// The die temperature in °C (the temperature sensor must be running: `t`).
    pub fn blocking_temperature(&mut self, t: &Temperature) -> Result<f32, Error> {
        let code = self.blocking_read(t.channel())?;
        Ok(t.celsius(code))
    }

    /// Convert `unit`'s self-diagnosis voltage `mode` (16-bit signed; see [`Diag`]).
    pub fn blocking_self_diagnosis(&mut self, unit: Unit, mode: Diag) -> Result<i16, Error> {
        let mut out = [0];
        self.blocking_scan(&[Channel::self_diagnosis(unit)], &mut out, Some(mode))?;
        Ok(out[0] as i16)
    }
}

impl<'d> Adc<'d, Async> {
    /// [`Adc::new_blocking`], plus async reads: scan group 0's scan-end interrupt (`ADC_ADI0`)
    /// bound to `I`'s slot. Blocking reads work too.
    pub fn new<I: Interrupt>(
        _peri: Peri<'d, crate::peripherals::ADC_B>,
        _irq: impl Binding<I, InterruptHandler> + 'd,
        config: Config,
    ) -> Self {
        let mut this = Self::new_inner(config);
        icu::bind(I::IRQ, EVENT_ADI0);
        icu::clear(I::IRQ);
        cortex_m::peripheral::NVIC::unpend(I::IRQ);
        // Safety: InterruptHandler is bound to this slot.
        unsafe { cortex_m::peripheral::NVIC::unmask(I::IRQ) };
        pac::ADC_B.adintcr().write_value(pac::adc::regs::Adintcr(1));
        this.slot = Some(I::IRQ);
        this
    }

    /// Start the scan and wait for its end on the interrupt. Dropped early, the scan's unit is
    /// stopped and the scan-end flag and interrupt cleared.
    async fn scan(&mut self, chs: &[Channel<'_>], out: &mut [u16], diag: Option<Diag>) -> Result<(), Error> {
        let slot = self.slot.unwrap();
        let unit = self.start(chs, diag)?;
        let guard = OnDrop::new(move || {
            let r = pac::ADC_B;
            // Force-stop only a unit still converting (Table 53.56).
            if r.adsr().read().0 & (1 << unit as u32) != 0 {
                r.adstopr().write_value(pac::adc::regs::Adstopr(1 << (8 * unit as u32)));
                wait("stop", || r.adsr().read().0 & (1 << unit as u32) == 0);
            }
            r.adscanendscr().write_value(pac::adc::regs::Adscanendscr(1));
            r.adrefcr().write_value(pac::adc::regs::Adrefcr(0));
            icu::clear(slot);
            cortex_m::peripheral::NVIC::unpend(slot);
        });
        poll_fn(|cx| {
            WAKER.register(cx.waker());
            if pac::ADC_B.adscanendsr().read().0 & 1 != 0 {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
        guard.defuse();
        self.finish(unit, chs, out)
    }

    /// Convert one channel (12-bit), waiting on the interrupt.
    pub async fn read(&mut self, ch: Channel<'_>) -> Result<u16, Error> {
        let mut out = [0];
        self.scan(&[ch], &mut out, None).await?;
        Ok(out[0])
    }

    /// Convert up to 8 channels in one scan (see [`Adc::blocking_read_many`]).
    pub async fn read_many(&mut self, chs: &[Channel<'_>], out: &mut [u16]) -> Result<(), Error> {
        assert_eq!(chs.len(), out.len(), "embassy-ra: ADC read_many lengths differ");
        if chs.is_empty() {
            return Ok(());
        }
        self.scan(chs, out, None).await
    }

    /// The die temperature in °C (see [`Adc::blocking_temperature`]).
    pub async fn temperature(&mut self, t: &Temperature<'_>) -> Result<f32, Error> {
        let code = self.read(t.channel()).await?;
        Ok(t.celsius(code))
    }
}

/// Clear the error flags (ADERSR) and the overflow flags (ADOVFERSR, ADOVFCHSR0, ADOVFEXSR).
fn clear_error_flags() {
    let r = pac::ADC_B;
    r.aderscr().write_value(pac::adc::regs::Aderscr(0b11));
    r.adovferscr().write_value(pac::adc::regs::Adovferscr(0b11));
    r.adovfchscr0().write_value(pac::adc::regs::Adovfchscr0(0x7F_FFFF)); // AN000..AN022
    r.adovfexscr().write_value(pac::adc::regs::Adovfexscr(0x0077_0373)); // ADOVFEXSCR's bits
}

/// Self-calibrate `unit`: internal circuit, then gain and offset, both started by one write; the
/// hardware runs them in order (ADCALSTR note 1, 53.3.8.2).
fn calibrate(unit: Unit) {
    let r = pac::ADC_B;
    let u = unit as u32;
    r.adcalendscr().write_value(pac::adc::regs::Adcalendscr(1 << u));
    r.adcalstr().write_value(pac::adc::regs::Adcalstr(0b011 << (8 * u)));
    wait("calibration", || {
        r.adcalendsr().read().0 & (1 << u) != 0 && r.adsr().read().0 & (1 << (16 + u)) == 0
    });
    r.adcalendscr().write_value(pac::adc::regs::Adcalendscr(1 << u));
    if r.adersr().read().0 & (1 << u) != 0 {
        panic!("embassy-ra: ADC unit {} calibration error", u);
    }
}

impl<M: Mode> Drop for Adc<'_, M> {
    fn drop(&mut self) {
        let r = pac::ADC_B;
        if let Some(slot) = self.slot {
            r.adintcr().write_value(pac::adc::regs::Adintcr(0));
            cortex_m::peripheral::NVIC::mask(slot);
            icu::unbind(slot, EVENT_ADI0);
            icu::clear(slot);
            cortex_m::peripheral::NVIC::unpend(slot);
        }
        // Force-stop only a unit still converting (Table 53.56).
        if r.adsr().read().0 & 0b11 != 0 {
            r.adstopr().write_value(pac::adc::regs::Adstopr(ADSTOPR_BOTH));
            wait("stop", || r.adsr().read().0 & 0b11 == 0);
        }
        r.adsger().write_value(pac::adc::regs::Adsger(0));
        r.adclkenr().write_value(pac::adc::regs::Adclkenr(0));
        wait("clock stop", || r.adclksr().read().0 & 1 == 0);
        crate::shared::modify_mstp(crate::shared::MstpReg::D, |v| v | MSTPD_ADC);
        // The A/D shut-down time before anyone releases the module stop again (53.11.6, Table
        // 62.91: 1 µs).
        delay_us(1);
        crate::claim::release_own(Resource::Peripheral(crate::peripheral_index::ADC_B));
    }
}

/// A pin handed to the ADC as its analog input; back to its reset state on drop.
pub struct AnalogPin<'d> {
    channel: u8,
    _pin: PeripheralPin<'d>,
}

impl<'d> AnalogPin<'d> {
    /// Route `pin` to its analog input (PMR, PDR, PSEL 0, then ASEL, 20.6). Panics if the other
    /// core holds the pin.
    pub fn new(pin: Peri<'d, impl AdcPin>) -> Self {
        let channel = pin.channel();
        Self {
            channel,
            _pin: PeripheralPin::new_analog(pin),
        }
    }

    /// The pin's conversion channel.
    pub fn channel(&self) -> Channel<'_> {
        Channel::new(self.channel)
    }
}

/// The temperature sensor, running (55.3.2).
pub struct Temperature<'d> {
    high: CalPoint,
    cal: (u16, u16),
    _p: PhantomData<&'d ()>,
}

impl<'d> Temperature<'d> {
    /// Start the sensor: the latch closed (TEMPRCR.TSNKEEP, once per reset), TSEN, the 30 µs
    /// stabilization time, then output to the ADC (TSOE) (Fig 6.7 "TSN is used as sensor but not
    /// reset", Fig 55.2, Table 55.2). `high` is this part's TSCDR calibration point (see
    /// [`CalPoint`]).
    ///
    /// Panics if TEMPRCR was locked with TSNKEEP clear (TEMPRLR takes only two writes per reset,
    /// 6.2.10), or if the other core holds the sensor.
    pub fn new(_tsn: Peri<'d, crate::peripherals::TSN>, high: CalPoint) -> Self {
        crate::claim::claim_or_panic(Resource::Peripheral(crate::peripheral_index::TSN));
        close_tsn_latch();
        crate::shared::modify_mstp(crate::shared::MstpReg::D, |v| v & !MSTPD_TSN);
        let r = pac::TSN;
        r.tscr().write_value(pac::tsn::regs::Tscr(TSCR_TSEN));
        delay_us(30);
        r.tscr().write_value(pac::tsn::regs::Tscr(TSCR_TSEN | TSCR_TSOE));
        Self {
            high,
            cal: Self::calibration(),
            _p: PhantomData,
        }
    }

    /// The factory calibration values: (CAL−40 from TSCDR2, CAL105/CAL125 from TSCDR), 12-bit
    /// readings at AVCC0 = VREFH0 = 3.3 V (55.2.2, 55.2.3).
    pub fn calibration() -> (u16, u16) {
        // Safety: the TSD area's read-only calibration words, read as 32-bit words as required.
        unsafe {
            (
                (TSCDR2.read_volatile() & 0xFFF) as u16, // raw-reg: flash-resident calibration data, not a register
                (TSCDR.read_volatile() & 0xFFF) as u16,  // raw-reg: flash-resident calibration data, not a register
            )
        }
    }

    /// The sensor's conversion channel, valid while it runs.
    pub fn channel(&self) -> Channel<'_> {
        Channel::new(CH_TEMPERATURE)
    }

    /// °C for a 12-bit reading of the sensor.
    pub fn celsius(&self, code: u16) -> f32 {
        celsius(code, self.cal.0, self.cal.1, self.high)
    }
}

/// TEMPRCR.TSNKEEP = 1 if it isn't yet: unlock TEMPRLR, set it, lock (Fig 6.7, steps 1b–3b),
/// with PRCR.PRC5 open around it (6.2.9). TEMPRCR keeps its value across most resets, so it is
/// often already set.
fn close_tsn_latch() {
    let s = pac::SYSC;
    if s.temprcr().read().0 & TEMPRCR_TSNKEEP != 0 {
        return;
    }
    crate::shared::with_register_lock(|| {
        let prcr = s.prcr_s().read().0 & 0xFF;
        s.prcr_s()
            .write_value(pac::sysc::regs::PrcrS(PRCR_KEY | prcr | PRCR_PRC5));
        s.temprlr().write_value(pac::sysc::regs::Temprlr(0));
        s.temprcr()
            .write_value(pac::sysc::regs::Temprcr(s.temprcr().read().0 | TEMPRCR_TSNKEEP));
        s.temprlr().write_value(pac::sysc::regs::Temprlr(1));
        s.prcr_s().write_value(pac::sysc::regs::PrcrS(PRCR_KEY | prcr));
    });
    if s.temprcr().read().0 & TEMPRCR_TSNKEEP == 0 {
        panic!("embassy-ra: TEMPRCR is locked with TSNKEEP clear; the temperature sensor needs it set (Fig 6.7)");
    }
}

impl Drop for Temperature<'_> {
    fn drop(&mut self) {
        // Output off, then the sensor (Fig 55.2 steps 10b, 11b).
        pac::TSN.tscr().write_value(pac::tsn::regs::Tscr(TSCR_TSEN));
        pac::TSN.tscr().write_value(pac::tsn::regs::Tscr(0));
        crate::shared::modify_mstp(crate::shared::MstpReg::D, |v| v | MSTPD_TSN);
        crate::claim::release_own(Resource::Peripheral(crate::peripheral_index::TSN));
    }
}

pub(crate) mod sealed {
    pub trait AdcPin {}
}

/// A pin carrying an analog input ANnnn.
#[allow(private_bounds)]
pub trait AdcPin: crate::gpio::Pin + sealed::AdcPin {
    /// The analog input number (ANnnn = n), the conversion channel.
    fn channel(&self) -> u8;
}

macro_rules! impl_adc_pin {
    ($pin:ident, $n:expr) => {
        impl sealed::AdcPin for crate::peripherals::$pin {}
        impl AdcPin for crate::peripherals::$pin {
            fn channel(&self) -> u8 {
                $n
            }
        }
    };
}
foreach_adc_pin!(impl_adc_pin);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn adclk_for() {
        assert_eq!(super::adclk_for(Hertz(125_000_000)), Ok((3, Hertz(41_666_666))));
        assert_eq!(super::adclk_for(Hertz(100_000_000)), Ok((2, Hertz(50_000_000))));
        assert_eq!(super::adclk_for(Hertz(62_500_000)), Ok((2, Hertz(31_250_000))));
        assert_eq!(super::adclk_for(Hertz(20_000_000)), Err(Hertz(20_000_000)));
        assert_eq!(super::adclk_for(Hertz(300_000_000)), Err(Hertz(300_000_000)));
    }

    #[test]
    fn timing_at_41mhz() {
        let t = timing(Hertz(41_666_666));
        assert_eq!(t.cst, 5);
        assert_eq!(t.sst, [9, 8, 17, 173]);
        assert_eq!((t.cal_sst, t.cal_cst), (9, 5));
    }

    #[test]
    fn timing_at_31mhz() {
        let f = 31_250_000u64;
        let t = timing(Hertz(f as u32));
        assert_eq!(t.cst, 4);
        assert_eq!(t.sst[3], 130);
        let ns = |states: u16| states as u64 * 1_000_000_000 / f;
        let t_ad = 1_000_000_000 / f; // 32 ns
        let t_cmp = ns(t.cst as u16);
        assert!((100..=200).contains(&t_cmp));
        assert!(ns(t.sst[0]) >= t_ad + 40 && ns(t.sst[0]) >= t_ad + t_cmp * 16 / 10);
        assert!(ns(t.sst[1]) >= 180 && ns(t.sst[2]) >= 400 && ns(t.sst[3]) >= 4150);
    }

    #[test]
    fn sst_registers() {
        assert_eq!(super::sst_registers(&[9, 8, 17, 173]), [9 | 8 << 16, 17 | 173 << 16]);
    }

    #[test]
    fn units() {
        assert_eq!(super::units(0x00), (true, false));
        assert_eq!(super::units(0x0E), (true, false)); // AN014
        assert_eq!(super::units(0x06), (false, true));
        assert_eq!(super::units(0x0F), (false, true)); // AN015
        assert_eq!(super::units(0x10), (true, true)); // AN016
        assert_eq!(super::units(0x64), (true, true));
        assert_eq!(super::units(0x65), (true, true));
        assert_eq!(super::units(0x60), (true, false));
        assert_eq!(super::units(0x61), (false, true));
    }

    #[test]
    fn unit_for_scan() {
        assert_eq!(super::unit_for_scan(&[0x10, 0x65]), Ok(Unit::Adc0));
        assert_eq!(super::unit_for_scan(&[0x06, 0x10]), Ok(Unit::Adc1));
        assert_eq!(super::unit_for_scan(&[0x00, 0x06]), Err(Error::UnitMismatch));
        assert_eq!(super::unit_for_scan(&[]), Ok(Unit::Adc0));
    }

    #[test]
    fn data_word() {
        assert_eq!(super::data_word(0x0000_0ABC), (0xABC, false));
        assert_eq!(super::data_word(0x8000_0FFF), (0xFFF, true));
    }

    #[test]
    fn overflow_is_a_reading() {
        assert_eq!(super::scan_result(false, false), Ok(()));
        // ERR from an overflow alone (input at VREFH or VREFL): clamped data, a valid reading.
        assert_eq!(super::scan_result(true, false), Ok(()));
        assert_eq!(super::scan_result(true, true), Err(Error::Conversion));
    }

    #[test]
    fn check_scan() {
        assert_eq!(super::check_scan(&[0x65, 0x64, 0x10]), Ok(Unit::Adc0));
        assert_eq!(super::check_scan(&[0x65, 0x65]), Err(Error::Duplicate));
        assert_eq!(super::check_scan(&[0x65; 9]), Err(Error::TooManyChannels));
        assert_eq!(super::check_scan(&[0x00, 0x06]), Err(Error::UnitMismatch));
    }

    #[test]
    fn celsius() {
        let (lo, hi) = (1000, 1800);
        assert!((super::celsius(lo, lo, hi, CalPoint::C105) + 40.0).abs() < 0.01);
        assert!((super::celsius(hi, lo, hi, CalPoint::C105) - 105.0).abs() < 0.01);
        assert!((super::celsius(1400, lo, hi, CalPoint::C105) - 32.5).abs() < 0.01);
        assert!((super::celsius(hi, lo, hi, CalPoint::C125) - 125.0).abs() < 0.01);
    }
}

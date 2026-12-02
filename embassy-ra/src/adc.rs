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

use core::mem::DropGuard;
use embassy_hal_internal::Peri;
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
const CH_DIAG0: u8 = 0x60; // raw-reg: a channel number (ADCHCR.CNVCS value)
const CH_DIAG1: u8 = 0x61; // raw-reg: a channel number (ADCHCR.CNVCS value)
const CH_TEMPERATURE: u8 = 0x64; // raw-reg: a channel number (ADCHCR.CNVCS value)
const CH_VREF: u8 = 0x65; // raw-reg: a channel number (ADCHCR.CNVCS value)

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
pub(crate) fn sst_registers(sst: &[u16; 4]) -> (Adsstr0, Adsstr1) {
    let mut a = Adsstr0(0);
    a.set_sst0(sst[0]);
    a.set_sst1(sst[1]);
    let mut b = Adsstr1(0);
    b.set_sst2(sst[2]);
    b.set_sst3(sst[3]);
    (a, b)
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
pub(crate) fn data_word(raw: Addr) -> (u16, bool) {
    (raw.data(), raw.err())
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

use pac::adc::regs::{
    Adcalstcr, Adcalstr, Adchcr, Adclkcr, Adcnvstr, Addopcrc, Addr, Aderscr, Adovfchscr0, Adovferscr, Adovfexscr,
    Adsstr0, Adsstr1, Adstopr,
};

/// ADCLKCR (53.2.2): PCLKA as the source (CLKSEL = 10), divided by `div` (DIVR = div − 1).
fn adclkcr(div: u8) -> Adclkcr {
    let mut v = Adclkcr(0);
    v.set_clksel(0b10);
    v.set_divr(div - 1);
    v
}

/// ADCNVSTR (53.2.30): both units' conversion states.
fn adcnvstr(t: &Timing) -> Adcnvstr {
    let mut v = Adcnvstr(0);
    v.set_cst(0, t.cst);
    v.set_cst(1, t.cst);
    v
}

/// ADCALSTCR (53.2.31): the calibration's sampling and conversion states.
fn adcalstcr(t: &Timing) -> Adcalstcr {
    let mut v = Adcalstcr(0);
    v.set_caladsst(t.cal_sst);
    v.set_caladcst(t.cal_cst);
    v
}

/// ADCHCRn (53.2.10) for channel `cnvcs` in scan group 0 (SGSEL = 1), with its sampling state
/// table; the self-diagnosis channels convert differentially (AINMD).
fn adchcr(cnvcs: u8) -> Adchcr {
    let mut v = Adchcr(0);
    v.set_sgsel(1);
    v.set_cnvcs(cnvcs);
    v.set_ainmd(matches!(cnvcs, CH_DIAG0 | CH_DIAG1));
    v.set_sstsel(sst_table(cnvcs));
    v
}

/// ADDOPCRCn (53.2.13): 12-bit unsigned results (ADPRC = 10, SIGNSEL); self-diagnosis 16-bit
/// signed (Tables 53.19/53.20).
fn addopcrc(cnvcs: u8) -> Addopcrc {
    let mut v = Addopcrc(0);
    if !matches!(cnvcs, CH_DIAG0 | CH_DIAG1) {
        v.set_adprc(0b10);
        v.set_signsel(true);
    }
    v
}

/// The writes that clear every error and overflow flag: ADERSCR, ADOVFERSCR, ADOVFCHSCR0
/// (AN000..AN022), ADOVFEXSCR (53.2.x clear registers, write 1).
fn error_clears() -> (Aderscr, Adovferscr, Adovfchscr0, Adovfexscr) {
    let mut e = Aderscr(0);
    let mut o = Adovferscr(0);
    for u in 0..2 {
        e.set_aderclr(u, true);
        o.set_adovfec(u, true);
    }
    let mut c = Adovfchscr0(0);
    for n in 0..23 {
        c.set_ovfchc(n, true);
    }
    let mut x = Adovfexscr(0);
    x.set_ovfexc0(true);
    x.set_ovfexc1(true);
    x.set_ovfexc4(true);
    x.set_ovfexc5(true);
    x.set_ovfexc6(true);
    x.set_ovfexf8(true);
    x.set_ovfexf9(true);
    x.set_ovfexf16(true);
    x.set_ovfexf17(true);
    x.set_ovfexc18(true);
    x.set_ovfexc20(true);
    x.set_ovfexc21(true);
    x.set_ovfexc22(true);
    (e, o, c, x)
}

/// ADCALSTR (53.2.29): internal circuit, then gain and offset calibration (ADCALST = 011) for
/// `unit`, the other unit's field 0.
fn calibration_start(unit: Unit) -> Adcalstr {
    let mut v = Adcalstr(0);
    v.set_adcalst(unit as usize, 0b011);
    v
}

/// ADSTOPR (53.2.21): force-stop `unit`.
fn stop_unit(unit: Unit) -> Adstopr {
    let mut v = Adstopr(0);
    v.set_adstop(unit as usize, true);
    v
}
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
    fn diagval(self) -> u8 {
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
        crate::shared::set_module_stop(crate::shared::Module::Adc, false);
        let r = pac::ADC_B;
        let pclka = pclka();
        let (div, adclk) =
            adclk_for(pclka).unwrap_or_else(|p| panic!("embassy-ra: PCLKA {} can't give ADCLK 25-50 MHz", p.0));
        // ADCLK changes with its supply off (53.8.2).
        r.adclkenr().write(|_| {});
        wait("clock stop", || !r.adclksr().read().clksr());
        r.adclkcr().write_value(adclkcr(div));
        r.adclkenr().write(|w| w.set_clken(true));
        wait("clock start", || r.adclksr().read().clksr());

        // SAR mode, single scan, both units; software start only, no interrupts, no channels.
        r.admdr().write(|_| {});
        r.adtrgenr().write(|_| {});
        r.adintcr().write(|_| {});
        r.adsger().write(|_| {});
        for n in 0..33 {
            r.adchcr(n).write(|_| {});
        }
        let t = timing(adclk);
        r.adcnvstr().write_value(adcnvstr(&t));
        let (s01, s23) = sst_registers(&t.sst);
        r.adsstr0().write_value(s01);
        r.adsstr1().write_value(s23);
        r.adcalstcr().write_value(adcalstcr(&t));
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
                r.adchcr(n).write(|_| {});
                continue;
            };
            r.adchcr(n).write_value(adchcr(ch.cnvcs));
            r.addopcra(n).write(|_| {});
            r.addopcrb(n).write(|_| {});
            r.addopcrc(n).write_value(addopcrc(ch.cnvcs));
        }
        let vref = chs.iter().any(|c| c.cnvcs == CH_VREF);
        r.adrefcr().write(|w| w.set_vde(vref));
        // Scan group 0 on `unit` (SGADS0: 0 unit 0, 1 unit 1).
        r.adsgcr0().write(|w| w.set_sgads(0, unit as u8));
        r.adsgdcr(0).write(|w| w.set_diagval(diag.map_or(0, |d| d.diagval())));
        r.adsger().write(|w| w.set_sgre(0, true));
        r.adscanendscr().write(|w| w.set_scendc(0, true));
        r.adstr(0).write(|w| w.set_adst(true));
        Ok(unit)
    }

    /// After the scan on `unit`: each channel's result, in order. A result flagged ERR is an
    /// error only if the unit reported a converter error (ADERSR); otherwise the flag is an
    /// overflow (the input was beyond VREFL/VREFH) and the data is clamped to 0 or full scale
    /// (53.5.12, 53.7.2).
    fn finish(&mut self, unit: Unit, chs: &[Channel<'_>], out: &mut [u16]) -> Result<(), Error> {
        let r = pac::ADC_B;
        r.adscanendscr().write(|w| w.set_scendc(0, true));
        r.adrefcr().write(|_| {});
        let mut flagged = false;
        for (o, ch) in out.iter_mut().zip(chs) {
            let (v, err) = if ch.cnvcs < CH_DIAG0 {
                data_word(r.addr(ch.cnvcs as usize).read())
            } else {
                let d = r.adexdr((ch.cnvcs - CH_DIAG0) as usize).read();
                (d.data(), d.err())
            };
            *o = v;
            flagged |= err;
        }
        scan_result(flagged, r.adersr().read().aderf(unit as usize))
    }

    fn blocking_scan(&mut self, chs: &[Channel<'_>], out: &mut [u16], diag: Option<Diag>) -> Result<(), Error> {
        let unit = self.start(chs, diag)?;
        wait("scan", || pac::ADC_B.adscanendsr().read().scendf(0));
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
        pac::ADC_B.adintcr().write(|w| w.set_adie(0, true));
        this.slot = Some(I::IRQ);
        this
    }

    /// Start the scan and wait for its end on the interrupt. Dropped early, the scan's unit is
    /// stopped and the scan-end flag and interrupt cleared.
    async fn scan(&mut self, chs: &[Channel<'_>], out: &mut [u16], diag: Option<Diag>) -> Result<(), Error> {
        let slot = self.slot.unwrap();
        let unit = self.start(chs, diag)?;
        let guard = DropGuard::new((), move |()| {
            let r = pac::ADC_B;
            // Force-stop only a unit still converting (Table 53.56).
            if r.adsr().read().adact(unit as usize) {
                r.adstopr().write_value(stop_unit(unit));
                wait("stop", || !r.adsr().read().adact(unit as usize));
            }
            r.adscanendscr().write(|w| w.set_scendc(0, true));
            r.adrefcr().write(|_| {});
            icu::clear(slot);
            cortex_m::peripheral::NVIC::unpend(slot);
        });
        poll_fn(|cx| {
            WAKER.register(cx.waker());
            if pac::ADC_B.adscanendsr().read().scendf(0) {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
        DropGuard::dismiss(guard);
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
    let (e, o, c, x) = error_clears();
    r.aderscr().write_value(e);
    r.adovferscr().write_value(o);
    r.adovfchscr0().write_value(c);
    r.adovfexscr().write_value(x);
}

/// Self-calibrate `unit`: internal circuit, then gain and offset, both started by one write; the
/// hardware runs them in order (ADCALSTR note 1, 53.3.8.2).
fn calibrate(unit: Unit) {
    let r = pac::ADC_B;
    let u = unit as usize;
    r.adcalendscr().write(|w| w.set_calendc(u, true));
    r.adcalstr().write_value(calibration_start(unit));
    wait("calibration", || {
        r.adcalendsr().read().calendf(u) && !r.adsr().read().calact(u)
    });
    r.adcalendscr().write(|w| w.set_calendc(u, true));
    if r.adersr().read().aderf(u) {
        panic!("embassy-ra: ADC unit {} calibration error", u);
    }
}

impl<M: Mode> Drop for Adc<'_, M> {
    fn drop(&mut self) {
        let r = pac::ADC_B;
        if let Some(slot) = self.slot {
            r.adintcr().write(|_| {});
            cortex_m::peripheral::NVIC::mask(slot);
            icu::unbind(slot, EVENT_ADI0);
            icu::clear(slot);
            cortex_m::peripheral::NVIC::unpend(slot);
        }
        // Force-stop only a unit still converting (Table 53.56).
        let busy = || {
            let s = r.adsr().read();
            s.adact(0) || s.adact(1)
        };
        if busy() {
            r.adstopr().write(|w| {
                w.set_adstop(0, true);
                w.set_adstop(1, true);
            });
            wait("stop", || !busy());
        }
        r.adsger().write(|_| {});
        r.adclkenr().write(|_| {});
        wait("clock stop", || !r.adclksr().read().clksr());
        crate::shared::set_module_stop(crate::shared::Module::Adc, true);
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
        crate::shared::set_module_stop(crate::shared::Module::Tsn, false);
        let r = pac::TSN;
        // TSCR (55.2.1): the sensor on, 30 µs, then its output.
        r.tscr().write(|w| w.set_tsen(true));
        delay_us(30);
        r.tscr().write(|w| {
            w.set_tsen(true);
            w.set_tsoe(true);
        });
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
    if s.temprcr().read().tsnkeep() {
        return;
    }
    crate::shared::with_register_lock(|| {
        // PRCR (19.2.1): the key with PRC5 opened, the other PRC bits as they were.
        let mut prcr = s.prcr_s().read();
        prcr.set_prkey(0xA5);
        let prc5 = prcr.prc5();
        prcr.set_prc5(true);
        s.prcr_s().write_value(prcr);
        s.temprlr().write(|_| {});
        s.temprcr().modify(|w| w.set_tsnkeep(true));
        s.temprlr().write(|w| w.set_lock(true));
        prcr.set_prc5(prc5);
        s.prcr_s().write_value(prcr);
    });
    if !s.temprcr().read().tsnkeep() {
        panic!("embassy-ra: TEMPRCR is locked with TSNKEEP clear; the temperature sensor needs it set (Fig 6.7)");
    }
}

impl Drop for Temperature<'_> {
    fn drop(&mut self) {
        // Output off, then the sensor (Fig 55.2 steps 10b, 11b).
        pac::TSN.tscr().write(|w| w.set_tsen(true));
        pac::TSN.tscr().write(|_| {});
        crate::shared::set_module_stop(crate::shared::Module::Tsn, true);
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
        let (a, b) = super::sst_registers(&[9, 8, 17, 173]);
        assert_eq!([a.0, b.0], [9 | 8 << 16, 17 | 173 << 16]);
    }

    /// The ADC register values equal what the bit-constant code before the PAC conversion wrote
    /// (ADCLKCR: CLKSEL 1:0 = 10, DIVR 18:16; ADCNVSTR: CST0 5:0, CST1 13:8; ADCALSTCR: CALADSST
    /// 9:0, CALADCST 21:16; ADCHCR: SGSEL 4:0 = 1, CNVCS 14:8, AINMD 15, SSTSEL 19:16; ADDOPCRC:
    /// ADPRC 17:16 = 10, SIGNSEL 20; the clear words), for each ADCLK the dividers give.
    #[test]
    fn adc_values() {
        for pclka in [Hertz(125_000_000), Hertz(100_000_000), Hertz(62_500_000)] {
            let (div, adclk) = super::adclk_for(pclka).unwrap();
            assert_eq!(adclkcr(div).0, 0b10 | (div as u32 - 1) << 16);
            let t = timing(adclk);
            assert_eq!(adcnvstr(&t).0, t.cst as u32 | (t.cst as u32) << 8);
            assert_eq!(adcalstcr(&t).0, t.cal_sst as u32 | (t.cal_cst as u32) << 16);
        }
        for cnvcs in [0u8, 11, 12, 16, 22, CH_DIAG0, CH_DIAG1, CH_TEMPERATURE, CH_VREF] {
            let diag = matches!(cnvcs, CH_DIAG0 | CH_DIAG1);
            let ainmd = if diag { 1 << 15 } else { 0 };
            assert_eq!(
                adchcr(cnvcs).0,
                1 | (cnvcs as u32) << 8 | ainmd | (sst_table(cnvcs) as u32) << 16
            );
            let fmt = if diag { 0 } else { 0b10 << 16 | 1 << 20 };
            assert_eq!(addopcrc(cnvcs).0, fmt);
        }
        let c = error_clears();
        assert_eq!((c.0.0, c.1.0, c.2.0, c.3.0), (0b11, 0b11, 0x7F_FFFF, 0x0077_0373));
        for u in [Unit::Adc0, Unit::Adc1] {
            let u32_ = u as u32;
            assert_eq!(calibration_start(u).0, 0b011 << (8 * u32_));
            assert_eq!(stop_unit(u).0, 1 << (8 * u32_));
            // The per-unit status bits the driver reads (53.2.11.1 ADSR ADACTn 0/1, CALACTn 16/17;
            // ADERSR ADERFn 0/1; ADCALENDSR CALENDFn 0/1) and ADSGCR0.SGADS0 = unit.
            let i = u as usize;
            let s = crate::pac::adc::regs::Adsr(1 << u32_ | 1 << (16 + u32_));
            assert!(s.adact(i) && s.calact(i) && !s.adact(1 - i) && !s.calact(1 - i));
            assert!(crate::pac::adc::regs::Adersr(1 << u32_).aderf(i));
            assert!(crate::pac::adc::regs::Adcalendsr(1 << u32_).calendf(i));
            let mut g = crate::pac::adc::regs::Adsgcr0(0);
            g.set_sgads(0, u as u8);
            assert_eq!(g.0, u32_);
        }
        // Scan group 0's end clear, enable and interrupt (ADSCANENDSCR, ADSGER, ADINTCR: bit 0).
        let mut c = crate::pac::adc::regs::Adscanendscr(0);
        c.set_scendc(0, true);
        assert_eq!(c.0, 1);
        let mut e = crate::pac::adc::regs::Adsger(0);
        e.set_sgre(0, true);
        assert_eq!(e.0, 1);
        let mut n = crate::pac::adc::regs::Adintcr(0);
        n.set_adie(0, true);
        assert_eq!(n.0, 1);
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
        assert_eq!(
            super::data_word(crate::pac::adc::regs::Addr(0x0000_0ABC)),
            (0xABC, false)
        );
        assert_eq!(
            super::data_word(crate::pac::adc::regs::Addr(0x8000_0FFF)),
            (0xFFF, true)
        );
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

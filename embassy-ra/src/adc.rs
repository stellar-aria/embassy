//! The 16-bit A/D converter, ADC16H (User's Manual section 53), in SAR mode: 12-bit conversions.
//!
//! `ADC_B` holds both converter units, ADC0 and ADC1. Analog inputs AN000–AN005, AN012 and AN014
//! are unit 0's, AN006–AN011, AN013 and AN015 unit 1's, and AN016–AN022 and the internal
//! channels (temperature sensor, internal reference) either's (Tables 53.4, 53.5). A read picks
//! the unit its channels need.
//!
//! ADCLK is PCLKA divided down to at most 50 MHz (25–60 MHz allowed, Table 62.91); the
//! conversion and sampling times follow from it.

use crate::time::Hertz;

/// An ADC error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The channels of one scan need both units (a scan runs on one, 53.3.6).
    UnitMismatch,
    /// More than 8 channels in one scan (SAR mode's limit, 53.3.6).
    TooManyChannels,
    /// The converter flagged the result as not guaranteed (ADDRn/ADEXDRn.ERR).
    Conversion,
    /// Self-calibration reported an error (ADERSR).
    Calibration,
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

/// Something to convert: an analog input (from an [`AnalogPin`]) or an internal channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Channel {
    /// ADCHCRn.CNVCS (53.2.3.1).
    cnvcs: u8,
}

// Conversion channels (ADCHCRn.CNVCS, 53.2.3.1).
const CH_DIAG0: u8 = 0x60;
const CH_DIAG1: u8 = 0x61;
const CH_TEMPERATURE: u8 = 0x64;
const CH_VREF: u8 = 0x65;

impl Channel {
    /// Analog input ANnnn.
    pub(crate) const fn an(n: u8) -> Self {
        Self { cnvcs: n }
    }

    /// The temperature sensor (needs a [`Temperature`] running; [`Adc::blocking_temperature`]
    /// converts it to °C).
    pub const fn temperature() -> Self {
        Self { cnvcs: CH_TEMPERATURE }
    }

    /// The internal reference voltage, 0.77–0.84 V (Table 62.104).
    pub const fn vref() -> Self {
        Self { cnvcs: CH_VREF }
    }

    /// A unit's self-diagnosis voltage.
    pub(crate) const fn self_diagnosis(unit: Unit) -> Self {
        Self {
            cnvcs: match unit {
                Unit::Adc0 => CH_DIAG0,
                Unit::Adc1 => CH_DIAG1,
            },
        }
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

/// A data register's result (ADDRn/ADEXDRn: DATA 15:0, ERR 31).
pub(crate) fn data_word(raw: u32) -> Result<u16, Error> {
    if raw & (1 << 31) != 0 {
        Err(Error::Conversion)
    } else {
        Ok(raw as u16)
    }
}

/// The die temperature for a 12-bit temperature sensor reading `code`, from the factory values
/// CAL−40 (TSCDR2) and CAL at `high` (TSCDR) (55.3.1, two-point line). The calibration was
/// measured at AVCC0 = VREFH0 = 3.3 V.
pub fn celsius(code: u16, cal_m40: u16, cal_high: u16, high: CalPoint) -> f32 {
    let span = cal_high as f32 - cal_m40 as f32;
    -40.0 + (code as f32 - cal_m40 as f32) * (high.celsius() + 40.0) / span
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
        assert_eq!(super::data_word(0x0000_0ABC), Ok(0xABC));
        assert_eq!(super::data_word(0x8000_0ABC), Err(Error::Conversion));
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

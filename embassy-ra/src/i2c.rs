//! I²C bus interface, IIC (User's Manual section 39): IIC0–IIC2 as masters.
//!
//! The bit rate comes from PCLKB (IICφ = PCLKB / 2^CKS, 39.2.3) with the SCL synchronous circuit
//! and a one-stage digital noise filter on; it is computed as if SCL rose and fell instantly, so the
//! real rate (slowed by the bus's rise and fall times) is never above the requested one. A NACK, a
//! lost arbitration and a stuck bus (the hardware timeout, 39.12.1) end a transfer with an error
//! and a stop condition; the module is reset if the bus doesn't free.
//!
//! Pins: `SCLn_x` / `SDAn_x` at PSEL 00111b (20.6). The SCI's simple-I²C functions share those
//! names at other PSEL values and are not IIC pins.

use embassy_sync::waitqueue::AtomicWaker;

use crate::icu::Event;
use crate::pac;
use crate::time::Hertz;

/// An I²C error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The address or a data byte was not acknowledged.
    Nack(NackSource),
    /// SCL was stuck (the hardware timeout, 39.12.1).
    Timeout,
    /// The bus stayed busy (another master, or SDA/SCL held low) before a start condition.
    BusBusy,
    /// Another master won the bus (39.10.1).
    ArbitrationLost,
    /// A read of no bytes: a master receive clocks at least one byte (39.3.4).
    ZeroLengthRead,
}

/// What a NACK answered.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum NackSource {
    Address,
    Data,
}

impl embedded_hal_1::i2c::Error for Error {
    fn kind(&self) -> embedded_hal_1::i2c::ErrorKind {
        use embedded_hal_1::i2c::{ErrorKind, NoAcknowledgeSource};
        match self {
            Error::Nack(NackSource::Address) => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address),
            Error::Nack(NackSource::Data) => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Data),
            Error::Timeout | Error::BusBusy => ErrorKind::Bus,
            Error::ArbitrationLost => ErrorKind::ArbitrationLoss,
            Error::ZeroLengthRead => ErrorKind::Other,
        }
    }
}

/// I²C master configuration.
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub struct Config {
    /// The fastest bus speed wanted (at most 1 MHz): the driver takes the fastest rate at or
    /// below it that meets its mode's SCL timing ([`I2c::frequency`] reports it).
    pub frequency: Hertz,
    /// Turn on the pins' internal pull-ups (weak: for short buses and tests; real buses want
    /// external pull-ups).
    pub pullup: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            frequency: Hertz::khz(100),
            pullup: false,
        }
    }
}

// ICSR2 (39.2.10).
pub(crate) const ICSR2_TMOF: u8 = 1 << 0;
pub(crate) const ICSR2_AL: u8 = 1 << 1;
pub(crate) const ICSR2_NACKF: u8 = 1 << 4;

/// The error, if any, an ICSR2 value shows: the timeout first, then a lost arbitration, then a
/// NACK (of the address if `address_phase`).
pub(crate) fn classify(icsr2: u8, address_phase: bool) -> Option<Error> {
    if icsr2 & ICSR2_TMOF != 0 {
        Some(Error::Timeout)
    } else if icsr2 & ICSR2_AL != 0 {
        Some(Error::ArbitrationLost)
    } else if icsr2 & ICSR2_NACKF != 0 {
        Some(Error::Nack(if address_phase {
            NackSource::Address
        } else {
            NackSource::Data
        }))
    } else {
        None
    }
}

/// A bit rate setting: ICMR1.CKS, ICBRH.BRH, ICBRL.BRL, and the rate they give (with tr = tf = 0).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct BitRate {
    pub cks: u8,
    pub brh: u8,
    pub brl: u8,
    pub actual: Hertz,
    /// Fast-mode Plus (above 400 kHz): ICFER.FMPE.
    pub fast_plus: bool,
}

/// SCL low and high minimums in ns per mode (I²C-bus specification UM10204, which 39.2.16 refers
/// to): Standard (≤ 100 kHz), Fast (≤ 400 kHz), Fast-mode Plus (≤ 1 MHz).
fn scl_minimums(rate: u32) -> (u64, u64) {
    match rate {
        0..=100_000 => (4_700, 4_000),
        100_001..=400_000 => (1_300, 600),
        _ => (500, 260),
    }
}

/// The fastest setting at or below `want` (clamped to 1 MHz) whose SCL low and high times meet the
/// mode's minimums, with SCLE = 1, NFE = 1 and one filter stage: SCL low = (BRL + c) / IICφ and high
/// = (BRH + c) / IICφ, c = 4 for CKS = 0 and 3 otherwise (39.2.16 formulas (3), (5)).
pub(crate) fn bit_rate(pclkb: Hertz, want: Hertz) -> BitRate {
    let want = want.0.clamp(1, 1_000_000);
    let (min_low, min_high) = scl_minimums(want);
    let mut best: Option<BitRate> = None;
    for cks in 0..8u8 {
        let f = (pclkb.0 >> cks) as u64;
        let c = if cks == 0 { 4 } else { 3 };
        let counts = |ns: u64| (ns * f).div_ceil(1_000_000_000);
        // The shortest period for `want`, split in the minimums' proportion, each half at least
        // its minimum.
        let total = (f).div_ceil(want as u64);
        let mut low = counts(min_low).max((total * min_low).div_ceil(min_low + min_high));
        let mut high = counts(min_high).max(2 + c);
        if low + high < total {
            high = total - low;
        }
        low = low.max(c);
        let (brl, brh) = (low - c, high - c);
        if brl > 31 || brh > 31 || brh < 2 {
            continue;
        }
        let actual = Hertz((f / (low + high)) as u32);
        if actual.0 <= want && best.is_none_or(|b| actual.0 > b.actual.0) {
            best = Some(BitRate {
                cks,
                brh: brh as u8,
                brl: brl as u8,
                actual,
                fast_plus: want > 400_000,
            });
        }
    }
    best.unwrap_or_else(|| panic!("embassy-ra: no I2C bit rate for {} Hz from PCLKB {} Hz", want, pclkb.0))
}

/// [`crate::gpio::check_groups`], for the hardware tests.
#[cfg(feature = "_test")]
#[doc(hidden)]
pub fn __test_check_groups(pins: &[(&'static str, Option<char>)]) -> Result<(), crate::gpio::GroupMismatch> {
    crate::gpio::check_groups(pins)
}

pub(crate) mod sealed {
    pub trait Instance {
        /// 0, 1 or 2.
        const INDEX: usize;
        fn regs() -> crate::pac::iic::Iic;
    }
}

/// The wakers of IIC0–IIC2's async transfers.
pub(crate) static WAKERS: [AtomicWaker; 3] = [const { AtomicWaker::new() }; 3];

/// An IIC channel: `IIC0`, `IIC1` or `IIC2`.
#[allow(private_bounds)]
pub trait Instance: sealed::Instance + embassy_hal_internal::PeripheralType + 'static {
    /// MSTPCRB bit (11.2): MSTPB9 for IIC0, 8 for IIC1, 7 for IIC2.
    const MSTPB: u32;
    /// The claim table's index for the channel.
    const CLAIM: u16;
    /// IICn_RXI, IICn_TXI, IICn_TEI, IICn_EEI (Table 14.5).
    const RXI: Event;
    const TXI: Event;
    const TEI: Event;
    const EEI: Event;
}

macro_rules! instance {
    ($name:ident, $index:expr, $mstpb:expr, $event:expr) => {
        impl sealed::Instance for crate::peripherals::$name {
            const INDEX: usize = $index;
            fn regs() -> pac::iic::Iic {
                pac::$name
            }
        }
        impl Instance for crate::peripherals::$name {
            const MSTPB: u32 = $mstpb;
            const CLAIM: u16 = crate::peripheral_index::$name;
            const RXI: Event = Event($event);
            const TXI: Event = Event($event + 1);
            const TEI: Event = Event($event + 2);
            const EEI: Event = Event($event + 3);
        }
    };
}
// Events: IIC0 0x09C..0x09F, IIC1 0x0A1..0x0A4, IIC2 0x0A6..0x0A9 (RXI, TXI, TEI, EEI).
instance!(IIC0, 0, 9, 0x09C);
instance!(IIC1, 1, 8, 0x0A1);
instance!(IIC2, 2, 7, 0x0A6);

macro_rules! pin_trait {
    ($trait:ident, $what:literal) => {
        #[doc = concat!("A pin that can carry `T`'s ", $what, ".")]
        pub trait $trait<T: Instance>: crate::gpio::Pin {
            /// PmnPFS.PSEL for the function.
            fn psel(&self) -> u8;
            /// The pin group (`_A`, `_B`), if the function has one.
            fn group(&self) -> Option<char>;
        }
    };
}
pin_trait!(SclPin, "SCL");
pin_trait!(SdaPin, "SDA");

macro_rules! impl_i2c_pin {
    ($pin:ident, $inst:ident, $trait:ident, $psel:expr, $group:expr) => {
        impl $trait<crate::peripherals::$inst> for crate::peripherals::$pin {
            fn psel(&self) -> u8 {
                $psel
            }
            fn group(&self) -> Option<char> {
                $group
            }
        }
    };
}
foreach_i2c_pin!(impl_i2c_pin);

#[cfg(test)]
mod tests {
    use super::*;

    const PCLKB: Hertz = Hertz(62_500_000);

    /// SCL low and high times in ns for a [`BitRate`] (formula (5)/(3), tr = tf = 0).
    fn times(b: &BitRate, pclkb: Hertz) -> (u64, u64) {
        let f = (pclkb.0 >> b.cks) as u64;
        let c = if b.cks == 0 { 4 } else { 3 };
        let ns = |n: u64| n * 1_000_000_000 / f;
        (ns(b.brl as u64 + c), ns(b.brh as u64 + c))
    }

    fn check(b: &BitRate, pclkb: Hertz, want: u32, min_low: u64, min_high: u64) {
        let (lo, hi) = times(b, pclkb);
        assert!(b.actual.0 <= want, "{want}: {:?}", b);
        assert!(lo >= min_low && hi >= min_high, "{want}: low {lo} high {hi} {:?}", b);
        assert!(b.brl <= 31 && b.brh <= 31 && b.brh >= 2, "{:?}", b);
        let f = (pclkb.0 >> b.cks) as u64;
        let c = if b.cks == 0 { 4 } else { 3 };
        assert_eq!(b.actual.0 as u64, f / (b.brl as u64 + b.brh as u64 + 2 * c));
    }

    #[test]
    fn bit_rate_standard() {
        let b = bit_rate(PCLKB, Hertz::khz(100));
        check(&b, PCLKB, 100_000, 4_700, 4_000);
        assert!(b.actual.0 >= 90_000, "{:?}", b);
    }

    #[test]
    fn bit_rate_fast() {
        let b = bit_rate(PCLKB, Hertz::khz(400));
        check(&b, PCLKB, 400_000, 1_300, 600);
        assert!(b.actual.0 >= 360_000, "{:?}", b);
    }

    #[test]
    fn bit_rate_fast_plus() {
        let b = bit_rate(PCLKB, Hertz::mhz(1));
        check(&b, PCLKB, 1_000_000, 500, 260);
        assert_eq!(bit_rate(PCLKB, Hertz::mhz(3)), b);
    }

    #[test]
    fn bit_rate_slow() {
        let b = bit_rate(PCLKB, Hertz::khz(10));
        check(&b, PCLKB, 10_000, 4_700, 4_000);
    }

    #[test]
    fn bit_rate_never_above() {
        for pclkb in [PCLKB, Hertz(31_250_000)] {
            for want in [50_000, 123_000, 333_000, 401_000, 777_000] {
                let b = bit_rate(pclkb, Hertz(want));
                assert!(b.actual.0 <= want, "{pclkb:?} {want}: {:?}", b);
            }
        }
    }

    #[test]
    fn classify() {
        const TMOF: u8 = 1 << 0;
        const AL: u8 = 1 << 1;
        const NACKF: u8 = 1 << 4;
        assert_eq!(super::classify(TMOF, false), Some(Error::Timeout));
        assert_eq!(super::classify(AL, true), Some(Error::ArbitrationLost));
        assert_eq!(super::classify(NACKF, true), Some(Error::Nack(NackSource::Address)));
        assert_eq!(super::classify(NACKF, false), Some(Error::Nack(NackSource::Data)));
        assert_eq!(super::classify(0, true), None);
        assert_eq!(super::classify(TMOF | NACKF, true), Some(Error::Timeout));
    }
}

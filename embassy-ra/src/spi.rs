//! Serial Peripheral Interface (User's Manual section 43): SPI0 and SPI1 as masters.
//!
//! The SPI's signals are named by channel letter: A for SPI0 (`MOSIA`, `RSPCKA`, `SSLA0`), B for
//! SPI1. A pin's function name also carries a pin group, `_A`, `_B` or `_C` (`MOSIA_B`): all the
//! pins one SPI uses must come from the same group (20.6). The pin traits below are generated from
//! the manual's pin-function tables (section 20.6, through `renesas-ra-metapac`'s metadata).
//!
//! The operation clock (TCLK) is PCLKA (SPCR.BPEN = 1, the synchronization circuit bypassed,
//! 43.2.3); the bit rate is TCLK / (2 × (SPBR + 1) × 2^BRDV) (43.2.5).

use embedded_hal_1::spi::{Mode, Phase, Polarity};

use crate::icu::Event;
use crate::pac;
use crate::time::Hertz;

/// Bit order of each word on the wire.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BitOrder {
    MsbFirst,
    LsbFirst,
}

/// SPI master configuration.
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub struct Config {
    /// The fastest bit rate wanted: the driver takes the fastest rate the divider gives at or
    /// below it ([`Spi::frequency`] reports it).
    pub frequency: Hertz,
    pub mode: Mode,
    pub bit_order: BitOrder,
    /// The SSL signal the SPI drives during a transfer (`Some(0..=3)`, with that [`CsPin`]), or
    /// `None` for chip select by GPIO.
    pub cs: Option<u8>,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            frequency: Hertz::mhz(1),
            mode: embedded_hal_1::spi::MODE_0,
            bit_order: BitOrder::MsbFirst,
            cs: None,
        }
    }
}

/// The SPBR and BRDV settings for the fastest bit rate at or below `want` with operation clock
/// `tclk`, and that rate. If even the slowest setting (TCLK / 4096) is above `want`, the slowest.
pub(crate) fn divider_for(tclk: Hertz, want: Hertz) -> (u8, u8, Hertz) {
    let mut best = (255u8, 3u8, Hertz(tclk.0 / 4096));
    for brdv in 0..4u8 {
        let unit = 2u64 << brdv; // 2 × 2^BRDV
        // The smallest SPBR + 1 with tclk / (unit × (SPBR + 1)) <= want.
        let n1 = (tclk.0 as u64).div_ceil(unit * want.0.max(1) as u64).max(1);
        if n1 > 256 {
            continue;
        }
        let rate = Hertz((tclk.0 as u64 / (unit * n1)) as u32);
        if rate.0 > best.2.0 {
            best = ((n1 - 1) as u8, brdv, rate);
        }
    }
    best
}

/// SPCMDn (43.2.6) for one command: `mode`, `order`, `bits` per word (4–32), BRDV, and the SSL
/// signal asserted (SSLA; SSL0 when `cs` is `None`, which no pin then carries).
pub(crate) fn spcmd(mode: Mode, order: BitOrder, bits: u8, brdv: u8, cs: Option<u8>) -> u32 {
    let cpha = (mode.phase == Phase::CaptureOnSecondTransition) as u32;
    let cpol = (mode.polarity == Polarity::IdleHigh) as u32;
    let lsbf = (order == BitOrder::LsbFirst) as u32;
    cpha | cpol << 1
        | (brdv as u32 & 3) << 2
        | lsbf << 12
        | ((bits as u32 - 1) & 0x1F) << 16
        | (cs.unwrap_or(0) as u32 & 7) << 24
}

/// The pins' groups agree (20.6: one SPI's pins are all `_A`, all `_B` or all `_C`); else the
/// first two that differ.
pub(crate) fn check_groups(groups: &[Option<char>]) -> Result<(), (char, char)> {
    let mut seen: Option<char> = None;
    for g in groups.iter().flatten() {
        match seen {
            Some(s) if s != *g => return Err((s, *g)),
            _ => seen = Some(*g),
        }
    }
    Ok(())
}

/// [`check_groups`], for the hardware tests.
#[cfg(feature = "_test")]
#[doc(hidden)]
pub fn __test_check_groups(groups: &[Option<char>]) -> Result<(), (char, char)> {
    check_groups(groups)
}

pub(crate) mod sealed {
    pub trait Instance {
        const INDEX: u8;
        fn regs() -> crate::pac::spi::Spi;
    }
}

/// An SPI channel: `SPI0_B` or `SPI1_B`.
#[allow(private_bounds)]
pub trait Instance: sealed::Instance + embassy_hal_internal::PeripheralType + 'static {
    /// MSTPCRB bit (11.2): MSTPB19 for SPI0, MSTPB18 for SPI1.
    const MSTPB: u32;
    /// The claim table's index for the channel.
    const CLAIM: u16;
    /// SPIn_SPRI, receive buffer full (Table 14.5).
    const RXI: Event;
    /// SPIn_SPTI, transmit buffer empty (Table 14.5).
    const TXI: Event;
    /// SPIn_SPEI, error (Table 14.5).
    const ERI: Event;
    /// SPIn_SPCEND, communication end (Table 14.5).
    const CEI: Event;
}

macro_rules! instance {
    ($name:ident, $index:expr, $mstpb:expr, $event:expr) => {
        impl sealed::Instance for crate::peripherals::$name {
            const INDEX: u8 = $index;
            fn regs() -> pac::spi::Spi {
                pac::$name
            }
        }
        impl Instance for crate::peripherals::$name {
            const MSTPB: u32 = $mstpb;
            const CLAIM: u16 = crate::peripheral_index::$name;
            const RXI: Event = Event($event);
            const TXI: Event = Event($event + 1);
            const ERI: Event = Event($event + 3);
            const CEI: Event = Event($event + 4);
        }
    };
}
// Events: SPI0 0x318 (SPRI), 0x319 (SPTI), 0x31A (SPII), 0x31B (SPEI), 0x31C (SPCEND); SPI1 0x31D..0x321.
instance!(SPI0_B, 0, 19, 0x318);
instance!(SPI1_B, 1, 18, 0x31D);

macro_rules! pin_trait {
    ($trait:ident, $what:literal) => {
        #[doc = concat!("A pin that can carry `T`'s ", $what, ".")]
        pub trait $trait<T: Instance>: crate::gpio::Pin {
            /// PmnPFS.PSEL for the function.
            fn psel(&self) -> u8;
            /// The pin group (`_A`, `_B`, `_C`), if the function has one.
            fn group(&self) -> Option<char>;
        }
    };
}
pin_trait!(SckPin, "clock (RSPCK)");
pin_trait!(MosiPin, "MOSI");
pin_trait!(MisoPin, "MISO");

/// A pin that can carry one of `T`'s slave selects (SSLn0..SSLn3).
pub trait CsPin<T: Instance>: crate::gpio::Pin {
    /// PmnPFS.PSEL for the function.
    fn psel(&self) -> u8;
    /// The pin group (`_A`, `_B`, `_C`), if the function has one.
    fn group(&self) -> Option<char>;
    /// Which SSL (0–3).
    fn ssl(&self) -> u8;
}

macro_rules! impl_spi_pin {
    ($pin:ident, $inst:ident, Cs, $psel:expr, $group:expr, $ssl:expr) => {
        impl CsPin<crate::peripherals::$inst> for crate::peripherals::$pin {
            fn psel(&self) -> u8 {
                $psel
            }
            fn group(&self) -> Option<char> {
                $group
            }
            fn ssl(&self) -> u8 {
                $ssl
            }
        }
    };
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
foreach_spi_pin!(impl_spi_pin);

#[cfg(test)]
mod tests {
    use embedded_hal_1::spi::{MODE_0, MODE_3};

    use super::*;

    const TCLK: Hertz = Hertz(125_000_000);

    fn rate(tclk: Hertz, spbr: u8, brdv: u8) -> u32 {
        tclk.0 / (2 * (spbr as u32 + 1) << brdv)
    }

    #[test]
    fn divider_exact() {
        assert_eq!(divider_for(TCLK, Hertz(62_500_000)), (0, 0, Hertz(62_500_000)));
        let (spbr, brdv, actual) = divider_for(TCLK, Hertz::mhz(1));
        assert!(actual.0 <= 1_000_000);
        assert_eq!(actual.0, rate(TCLK, spbr, brdv));
        // No setting is faster and still at most 1 MHz.
        for b in 0..4 {
            for n in 0..=255u8 {
                let r = rate(TCLK, n, b);
                assert!(r > 1_000_000 || r <= actual.0, "SPBR {n} BRDV {b} gives {r}");
            }
        }
    }

    #[test]
    fn divider_never_above() {
        for want in [1_000, 7_000_000, 20_000_000, 33_000_000, 61_000_000, 200_000_000] {
            let (spbr, brdv, actual) = divider_for(TCLK, Hertz(want));
            assert!(actual.0 <= want || want < rate(TCLK, 255, 3), "{want}: {actual:?}");
            assert_eq!(actual.0, rate(TCLK, spbr, brdv));
        }
    }

    #[test]
    fn divider_floor() {
        assert_eq!(divider_for(TCLK, Hertz(1_000)), (255, 3, Hertz(125_000_000 / 4096)));
    }

    #[test]
    fn divider_follows_pclka() {
        assert_eq!(divider_for(Hertz(62_500_000), Hertz(62_500_000)).2, Hertz(31_250_000));
    }

    #[test]
    fn spcmd_word_and_mode() {
        // CPHA 0, CPOL 1, BRDV 3:2, LSBF 12, SPB 20:16 (bits − 1), SSLA 26:24 (43.2.6).
        let v = spcmd(MODE_3, BitOrder::MsbFirst, 16, 1, Some(2));
        assert_eq!(v, 1 | 1 << 1 | 1 << 2 | 0x0F << 16 | 2 << 24);
        let v = spcmd(MODE_0, BitOrder::LsbFirst, 8, 3, None);
        assert_eq!(v, 3 << 2 | 1 << 12 | 0x07 << 16);
        assert_eq!(spcmd(MODE_0, BitOrder::MsbFirst, 32, 0, None), 0x1F << 16);
    }

    #[test]
    fn pin_groups() {
        assert_eq!(check_groups(&[Some('B'), None, Some('B')]), Ok(()));
        assert_eq!(check_groups(&[None, None]), Ok(()));
        assert_eq!(check_groups(&[Some('A'), Some('B')]), Err(('A', 'B')));
    }
}

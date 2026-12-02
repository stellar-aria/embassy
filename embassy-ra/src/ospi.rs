//! Octal Serial Peripheral Interface, OSPI (User's Manual section 44): OSPI unit 0 as an xSPI
//! master for an octal NOR flash, in 1S-1S-1S and 8D-8D-8D.
//!
//! The controller's clock is OCTACLK, taken from PLL1Q; the bus clock SCLK is OCTACLK / 2. Chip
//! select 0 maps the device at 0x8000_0000, chip select 1 at 0x9000_0000 (256 MB each, ch11 Fig
//! 5.4); on the EK-RA8M2 the flash is on CS1 (P104).

use core::marker::PhantomData;

use embassy_hal_internal::Peri;

use crate::gpio::{Drive, PeripheralPin};
use crate::pac;
use crate::time::Hertz;

/// OCTACKDIVCR.OCTACKDIV codes and their divisions (9.2.40).
const OCTACKDIV: [(u8, u32); 10] = [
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

/// The fastest SCLK (OCTACLK / 2) at or below `max_sclk` with OCTACLK = `pll1q` / a division
/// OCTACKDIV offers: (OCTACKDIV code, SCLK). `None` if even /32 is too fast.
pub(crate) fn sclk_plan(pll1q: Hertz, max_sclk: Hertz) -> Option<(u8, Hertz)> {
    OCTACKDIV
        .iter()
        .map(|&(code, div)| (code, Hertz(pll1q.0 / div / 2)))
        .filter(|&(_, sclk)| sclk.0 <= max_sclk.0)
        .max_by_key(|&(_, sclk)| sclk.0)
}

macro_rules! pin_trait {
    ($trait:ident, $what:literal) => {
        #[doc = concat!("A pin that can carry OSPI0's ", $what, ".")]
        pub trait $trait: crate::gpio::Pin {
            /// PmnPFS.PSEL for the function.
            fn psel(&self) -> u8;
            /// The chip select (0, 1) or SIO index (0–7); 0 for the others.
            fn number(&self) -> u8;
        }
    };
}
pin_trait!(SclkPin, "clock (OM_0_SCLK)");
pin_trait!(CsPin, "chip select (OM_0_CS0, OM_0_CS1)");
pin_trait!(SioPin, "data line (OM_0_SIO0–7)");
pin_trait!(DqsPin, "data strobe (OM_0_DQS)");
pin_trait!(ResetPin, "device reset (OM_0_RESET)");

macro_rules! impl_ospi_pin {
    ($pin:ident, $trait:ident, $psel:expr, $n:expr) => {
        impl $trait for crate::peripherals::$pin {
            fn psel(&self) -> u8 {
                $psel
            }
            fn number(&self) -> u8 {
                $n
            }
        }
    };
}
foreach_ospi_pin!(impl_ospi_pin);

/// OSPI configuration.
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub struct Config {
    /// The fastest SCLK in 1S-1S-1S: 60 MHz, the controller's SDR limit without DQS (Table 62.64).
    pub max_sclk_s1: Hertz,
    /// The fastest SCLK in 8D-8D-8D: 133 MHz, the device's limit (MX25LW51245G; the controller
    /// takes 166 MHz at VSCR_1).
    pub max_sclk_d8: Hertz,
    /// Cycles CS stays high between frames (LIOCFGCSn.CSMIN + 1), from the device's tSHSL.
    pub cs_idle_cycles: u8,
    /// OM_RESET low time and the recovery after it, in µs.
    pub reset_low_us: u32,
    pub reset_recovery_us: u32,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            max_sclk_s1: Hertz::mhz(60),
            max_sclk_d8: Hertz::mhz(133),
            cs_idle_cycles: 8,
            reset_low_us: 10,
            reset_recovery_us: 450,
        }
    }
}

/// A SIO pin's (PSEL, index) and the pin.
fn sio<'d>(p: Peri<'d, impl SioPin>) -> (u8, u8, Peri<'d, crate::gpio::AnyPin>) {
    (p.psel(), p.number(), p.into())
}

/// MSTPCRB.MSTPB16: OSPI0 and DOTF0 (ch17).
const MSTPB_OSPI0: u32 = 1 << 16;

/// OSPI0 driving one device on chip select 0 or 1.
pub struct Ospi<'d> {
    cs: u8,
    sclk: Hertz,
    config: Config,
    _pins: [PeripheralPin<'d>; 11],
    _reset: Option<PeripheralPin<'d>>,
    _p: PhantomData<&'d ()>,
}

impl<'d> Ospi<'d> {
    /// OSPI0 on `cs`, with the data lines in SIO order, in 1S-1S-1S at up to
    /// `config.max_sclk_s1`. Panics if a SIO pin is out of order, PLL1 is off, or the other core
    /// holds OSPI0 or a pin.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        peri: Peri<'d, crate::peripherals::OSPI0_B>,
        sclk: Peri<'d, impl SclkPin>,
        cs: Peri<'d, impl CsPin>,
        sio0: Peri<'d, impl SioPin>,
        sio1: Peri<'d, impl SioPin>,
        sio2: Peri<'d, impl SioPin>,
        sio3: Peri<'d, impl SioPin>,
        sio4: Peri<'d, impl SioPin>,
        sio5: Peri<'d, impl SioPin>,
        sio6: Peri<'d, impl SioPin>,
        sio7: Peri<'d, impl SioPin>,
        dqs: Peri<'d, impl DqsPin>,
        config: Config,
    ) -> Self {
        Self::new_inner(
            peri,
            sclk,
            cs,
            [
                sio(sio0),
                sio(sio1),
                sio(sio2),
                sio(sio3),
                sio(sio4),
                sio(sio5),
                sio(sio6),
                sio(sio7),
            ],
            dqs,
            None,
            config,
        )
    }

    /// [`Self::new`], with the device's reset line (OM_0_RESET, driven through LIOCTL.RSTCS0).
    #[allow(clippy::too_many_arguments)]
    pub fn new_with_reset(
        peri: Peri<'d, crate::peripherals::OSPI0_B>,
        sclk: Peri<'d, impl SclkPin>,
        cs: Peri<'d, impl CsPin>,
        sio0: Peri<'d, impl SioPin>,
        sio1: Peri<'d, impl SioPin>,
        sio2: Peri<'d, impl SioPin>,
        sio3: Peri<'d, impl SioPin>,
        sio4: Peri<'d, impl SioPin>,
        sio5: Peri<'d, impl SioPin>,
        sio6: Peri<'d, impl SioPin>,
        sio7: Peri<'d, impl SioPin>,
        dqs: Peri<'d, impl DqsPin>,
        reset: Peri<'d, impl ResetPin>,
        config: Config,
    ) -> Self {
        let psel = reset.psel();
        let reset = PeripheralPin::new(reset, psel, Drive::Middle);
        Self::new_inner(
            peri,
            sclk,
            cs,
            [
                sio(sio0),
                sio(sio1),
                sio(sio2),
                sio(sio3),
                sio(sio4),
                sio(sio5),
                sio(sio6),
                sio(sio7),
            ],
            dqs,
            Some(reset),
            config,
        )
    }

    fn new_inner(
        _peri: Peri<'d, crate::peripherals::OSPI0_B>,
        sclk: Peri<'d, impl SclkPin>,
        cs: Peri<'d, impl CsPin>,
        sio: [(u8, u8, Peri<'d, crate::gpio::AnyPin>); 8],
        dqs: Peri<'d, impl DqsPin>,
        reset: Option<PeripheralPin<'d>>,
        config: Config,
    ) -> Self {
        for (i, (_, n, _)) in sio.iter().enumerate() {
            assert_eq!(
                *n as usize, i,
                "embassy-ra: OSPI data lines go in SIO order (sio{} got SIO{})",
                i, n
            );
        }
        let pll1q = pll1q();
        assert!(
            pll1q.0 != 0,
            "embassy-ra: OSPI takes OCTACLK from PLL1Q, and PLL1 is off"
        );
        let (div, sclk_hz) = sclk_plan(pll1q, config.max_sclk_s1)
            .unwrap_or_else(|| panic!("embassy-ra: no OSPI clock at or below {} Hz", config.max_sclk_s1.0));
        crate::claim::claim_or_panic(crate::claim::Resource::Peripheral(crate::peripheral_index::OSPI0_B));
        let cs_n = cs.number();
        let (sclk_psel, cs_psel, dqs_psel) = (sclk.psel(), cs.psel(), dqs.psel());
        let [s0, s1, s2, s3, s4, s5, s6, s7] = sio;
        // Drive per the OSPI AC timing conditions (Table 62.64): high-speed high on SCLK, SIO
        // and DQS, middle on CS.
        let hs =
            |(psel, _, p): (u8, u8, Peri<'d, crate::gpio::AnyPin>)| PeripheralPin::new(p, psel, Drive::HighSpeedHigh);
        let pins = [
            PeripheralPin::new(sclk, sclk_psel, Drive::HighSpeedHigh),
            PeripheralPin::new(cs, cs_psel, Drive::Middle),
            hs(s0),
            hs(s1),
            hs(s2),
            hs(s3),
            hs(s4),
            hs(s5),
            hs(s6),
            hs(s7),
            PeripheralPin::new(dqs, dqs_psel, Drive::HighSpeedHigh),
        ];
        set_clock(div);
        Self {
            cs: cs_n,
            sclk: sclk_hz,
            config,
            _pins: pins,
            _reset: reset,
            _p: PhantomData,
        }
    }

    /// The bus clock now.
    pub fn sclk(&self) -> Hertz {
        self.sclk
    }

    /// The chip select the device is on.
    pub fn chip_select(&self) -> u8 {
        self.cs
    }
}

/// OCTACLK = PLL1Q / `div`, then OSPI0 out of module stop once it's stable (ch17 note 3).
#[cfg(not(test))]
fn set_clock(div: u8) {
    crate::rcc::set_octaclk(crate::rcc::OctaClkSrc::Pll1Q, div);
    crate::shared::modify_mstp(crate::shared::MstpReg::B, |v| v & !MSTPB_OSPI0);
    while pac::MSTP.mstpcrb().read().0 & MSTPB_OSPI0 != 0 {}
}
#[cfg(test)]
fn set_clock(_div: u8) {}

#[cfg(not(test))]
fn pll1q() -> Hertz {
    crate::rcc::clocks().pll1q
}
#[cfg(test)]
fn pll1q() -> Hertz {
    unreachable!("host tests construct no OSPI")
}

impl Drop for Ospi<'_> {
    /// Module-stop OSPI0 and give it back; the pins return to what they were as they drop.
    fn drop(&mut self) {
        crate::shared::modify_mstp(crate::shared::MstpReg::B, |v| v | MSTPB_OSPI0);
        crate::claim::release_own(crate::claim::Resource::Peripheral(crate::peripheral_index::OSPI0_B));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::time::Hertz;

    #[test]
    fn sclk_from_pll1q() {
        // SCLK = OCTACLK / 2 (Table 44.2 / 9.2); OCTACKDIV codes from 9.2.40.
        let q = Hertz(333_333_333);
        assert_eq!(sclk_plan(q, Hertz::mhz(60)), Some((0b0101, Hertz(55_555_555))));
        assert_eq!(sclk_plan(q, Hertz::mhz(133)), Some((0b0001, Hertz(83_333_333))));
        assert_eq!(sclk_plan(q, Hertz(166_666_667)), Some((0b0000, Hertz(166_666_666))));
        assert_eq!(sclk_plan(q, Hertz::mhz(1)), None, "/32 gives 5.2 MHz, above 1 MHz");
        assert_eq!(sclk_plan(q, Hertz::mhz(6)), Some((0b1001, Hertz(5_208_333))));
    }
}

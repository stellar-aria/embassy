//! The clock plan: a pure function from [`Config`] to the clock tree, checked against the RA8M2's
//! group A limits. No register access here, so it is tested on the host.

use crate::time::Hertz;

const MOCO: Hertz = Hertz::mhz(8);

/// PLL1 input divider (PLLCCR.PLIDIV).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PllDiv {
    Div1,
    Div2,
    Div3,
}

impl PllDiv {
    pub(crate) const fn divisor(self) -> u32 {
        match self {
            Self::Div1 => 1,
            Self::Div2 => 2,
            Self::Div3 => 3,
        }
    }
    /// PLLCCR.PLIDIV.
    pub(crate) const fn bits(self) -> u8 {
        self.divisor() as u8 - 1
    }
}

/// Fractional part of the PLL1 multiplier (PLLCCR.PLLMULNF).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PllFrac {
    /// + 0
    None,
    /// + 1/3
    Third,
    /// + 1/2
    Half,
    /// + 2/3
    TwoThirds,
}

impl PllFrac {
    /// The fraction in sixths.
    const fn sixths(self) -> u64 {
        match self {
            Self::None => 0,
            Self::Third => 2,
            Self::Half => 3,
            Self::TwoThirds => 4,
        }
    }
    /// PLLCCR.PLLMULNF.
    pub(crate) const fn bits(self) -> u8 {
        match self {
            Self::None => 0,
            Self::Third => 1,
            Self::TwoThirds => 2,
            Self::Half => 3,
        }
    }
}

/// PLL1 output divider for the P, Q and R outputs (PLLCCR2.PLODIVx).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PllOutDiv {
    Div2,
    Div3,
    Div4,
    Div6,
    Div8,
    Div16,
}

impl PllOutDiv {
    pub(crate) const fn divisor(self) -> u32 {
        match self {
            Self::Div2 => 2,
            Self::Div3 => 3,
            Self::Div4 => 4,
            Self::Div6 => 6,
            Self::Div8 => 8,
            Self::Div16 => 16,
        }
    }
    /// PLLCCR2.PLODIVx: the divisor minus one.
    pub(crate) const fn bits(self) -> u8 {
        self.divisor() as u8 - 1
    }
}

/// PLL1 output divider for the Q and R outputs (PLLCCR2.PLODIVQ/PLODIVR): a different set from P's.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PllQrDiv {
    Div1_5,
    Div2,
    Div3,
    Div4,
    Div5,
    Div6,
    Div8,
    Div9,
}

impl PllQrDiv {
    /// The divisor × 2 (so 1.5 is exact).
    pub(crate) const fn twice_divisor(self) -> u64 {
        match self {
            Self::Div1_5 => 3,
            Self::Div2 => 4,
            Self::Div3 => 6,
            Self::Div4 => 8,
            Self::Div5 => 10,
            Self::Div6 => 12,
            Self::Div8 => 16,
            Self::Div9 => 18,
        }
    }
    /// PLLCCR2.PLODIVQ/R: the divisor minus one for 2..9, and 9 for 1.5.
    pub(crate) const fn bits(self) -> u8 {
        match self {
            Self::Div1_5 => 9,
            Self::Div2 => 1,
            Self::Div3 => 2,
            Self::Div4 => 3,
            Self::Div5 => 4,
            Self::Div6 => 5,
            Self::Div8 => 7,
            Self::Div9 => 8,
        }
    }
}

/// PLL1 configuration. VCO = MOSC / `div` × (`mul` + `frac`); the P output (PLL1P) can feed the
/// system clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Pll {
    pub div: PllDiv,
    /// Integer multiplier, 40..=300 (Table 9.1; PLLCCR.PLLMUL holds `mul - 1`). Out-of-range values
    /// always put the VCO out of range, so [`plan`] reports them as `VcoOutOfRange`.
    pub mul: u16,
    pub frac: PllFrac,
    pub p: PllOutDiv,
    pub q: PllQrDiv,
    pub r: PllQrDiv,
}

/// System clock source (SCKSCR.CKSEL).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SysClkSrc {
    /// 8 MHz middle-speed on-chip oscillator.
    Moco,
    /// Main oscillator.
    Mosc,
    /// PLL1 output P.
    Pll1P,
}

impl SysClkSrc {
    /// SCKSCR.CKSEL.
    pub(crate) const fn bits(self) -> u8 {
        match self {
            Self::Moco => 1,
            Self::Mosc => 3,
            Self::Pll1P => 5,
        }
    }
}

/// A system clock divider (SCKDIVCR / SCKDIVCR2 fields).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClkDiv {
    Div1,
    Div2,
    Div4,
    Div8,
    Div16,
    Div32,
    Div64,
    Div3,
    Div6,
    Div12,
    Div24,
}

impl ClkDiv {
    pub(crate) const fn divisor(self) -> u32 {
        match self {
            Self::Div1 => 1,
            Self::Div2 => 2,
            Self::Div4 => 4,
            Self::Div8 => 8,
            Self::Div16 => 16,
            Self::Div32 => 32,
            Self::Div64 => 64,
            Self::Div3 => 3,
            Self::Div6 => 6,
            Self::Div12 => 12,
            Self::Div24 => 24,
        }
    }
    /// The 4-bit field value: 0–6 for 1/2/…/64, 8–11 for 3/6/12/24.
    pub(crate) const fn bits(self) -> u8 {
        match self {
            Self::Div1 => 0,
            Self::Div2 => 1,
            Self::Div4 => 2,
            Self::Div8 => 3,
            Self::Div16 => 4,
            Self::Div32 => 5,
            Self::Div64 => 6,
            Self::Div3 => 8,
            Self::Div6 => 9,
            Self::Div12 => 10,
            Self::Div24 => 11,
        }
    }
    const fn is_ternary(self) -> bool {
        matches!(self, Self::Div3 | Self::Div6 | Self::Div12 | Self::Div24)
    }
    const fn is_binary(self) -> bool {
        !self.is_ternary() && !matches!(self, Self::Div1)
    }
}

/// Dividers from the system clock to each clock domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Dividers {
    pub cpu0: ClkDiv,
    pub cpu1: ClkDiv,
    pub iclk: ClkDiv,
    pub mriclk: ClkDiv,
    pub mrpclk: ClkDiv,
    pub pclka: ClkDiv,
    pub pclkb: ClkDiv,
    pub pclkc: ClkDiv,
    pub pclkd: ClkDiv,
    pub pclke: ClkDiv,
    pub bclk: ClkDiv,
}

impl Dividers {
    const fn all(d: ClkDiv) -> Self {
        Self {
            cpu0: d,
            cpu1: d,
            iclk: d,
            mriclk: d,
            mrpclk: d,
            pclka: d,
            pclkb: d,
            pclkc: d,
            pclkd: d,
            pclke: d,
            bclk: d,
        }
    }
    fn iter(&self) -> [ClkDiv; 11] {
        [
            self.cpu0,
            self.cpu1,
            self.iclk,
            self.mriclk,
            self.mrpclk,
            self.pclka,
            self.pclkb,
            self.pclkc,
            self.pclkd,
            self.pclke,
            self.bclk,
        ]
    }
}

/// Operating voltage mode (VSCR). `Vscr1` is needed for CPUCLK0 above 600 MHz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum VoltageScale {
    Vscr1,
    /// The reset value.
    Vscr2,
}

/// Clock tree configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub struct Config {
    /// Main oscillator (crystal) frequency, if one is fitted and should run.
    pub mosc: Option<Hertz>,
    /// PLL1, fed from the main oscillator.
    pub pll1: Option<Pll>,
    /// PLL2, fed from the main oscillator: the source of the USB clocks (and other peripheral
    /// clocks). Off unless set.
    pub pll2: Option<Pll2>,
    /// BCLKA, for the external bus and SDRAM (SDCLK). Off (SDCLK from BCLK) unless set.
    pub bclka: Option<Bclka>,
    pub sys: SysClkSrc,
    pub div: Dividers,
    pub voltage: VoltageScale,
}

impl Default for Config {
    /// The reset state: MOCO (8 MHz), every divider 1, VSCR_2.
    fn default() -> Self {
        Self {
            mosc: None,
            pll1: None,
            pll2: None,
            bclka: None,
            sys: SysClkSrc::Moco,
            div: Dividers::all(ClkDiv::Div1),
            voltage: VoltageScale::Vscr2,
        }
    }
}

/// PLL2 has PLL1's dividers, multiplier and ranges (Table 9.1; PLL2CCR/PLL2CCR2, 9.2.9–9.2.10).
pub type Pll2 = Pll;

/// BCLKA's source (BCKACR.BCKACKSEL, 9.2.62).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BclkaSrc {
    Moco,
    Pll1P,
    Pll2P,
    Pll1Q,
    Pll1R,
    Pll2Q,
    Pll2R,
}

impl BclkaSrc {
    pub(crate) const fn code(self) -> u8 {
        match self {
            Self::Moco => 0b0001,
            Self::Pll1P => 0b0101,
            Self::Pll2P => 0b0110,
            Self::Pll1Q => 0b0111,
            Self::Pll1R => 0b1000,
            Self::Pll2Q => 0b1001,
            Self::Pll2R => 0b1010,
        }
    }
}

/// BCLKA's division (BCKADIVCR.BCKACKDIV, 9.2.58). The register has no /3 or /5, though Table
/// 9.2 lists them; the register's codes are the ones offered.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BclkaDiv {
    Div1,
    Div2,
    Div4,
    Div6,
    Div8,
    Div10,
    Div16,
    Div32,
}

impl BclkaDiv {
    pub(crate) const fn code(self) -> u8 {
        match self {
            Self::Div1 => 0b0000,
            Self::Div2 => 0b0001,
            Self::Div4 => 0b0010,
            Self::Div6 => 0b0011,
            Self::Div8 => 0b0100,
            Self::Div10 => 0b0111,
            Self::Div16 => 0b1000,
            Self::Div32 => 0b1001,
        }
    }

    pub(crate) const fn divisor(self) -> u32 {
        match self {
            Self::Div1 => 1,
            Self::Div2 => 2,
            Self::Div4 => 4,
            Self::Div6 => 6,
            Self::Div8 => 8,
            Self::Div10 => 10,
            Self::Div16 => 16,
            Self::Div32 => 32,
        }
    }
}

/// The asynchronous external bus clock (BCLKA): with it set, the external bus, EBCLK and SDCLK
/// run from it (BCKCR.EBCKASEL = 1, 9.2.12) instead of BCLK.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Bclka {
    pub src: BclkaSrc,
    pub div: BclkaDiv,
}

/// BCLKA's limit and its source's (Table 9.2's "800 MHz" input column). BCLKA is SDCLK, whose
/// cycle time has a 7.52 ns floor (Table 62.49, tSDcyc), so 1 / 7.52 ns rather than Table 9.2's
/// rounded "133 MHz".
const BCLKA_MAX: u64 = 132_978_723;
const BCLKA_SRC_MAX: u64 = 800 * MHZ;

impl Pll {
    /// PLL2 for USB from a 24 MHz crystal: /1 × 80 = 1920 MHz VCO; P /8 = 240 MHz, Q /4 and R /4
    /// = 480 MHz (USBCLK = PLL2Q / 10 = 48 MHz, USB60CLK = PLL2Q / 8 = 60 MHz).
    pub const fn usb_24mhz() -> Self {
        Self {
            div: PllDiv::Div1,
            mul: 80,
            frac: PllFrac::None,
            p: PllOutDiv::Div8,
            q: PllQrDiv::Div4,
            r: PllQrDiv::Div4,
        }
    }
}

impl Config {
    /// [`Config::pll_1ghz`] with PLL2 for USB ([`Pll::usb_24mhz`]; a 24 MHz crystal).
    pub const fn pll_1ghz_usb(mosc: Hertz) -> Self {
        let mut c = Self::pll_1ghz(mosc);
        c.pll2 = Some(Pll::usb_24mhz());
        c
    }

    /// [`Self::pll_1ghz_usb`] with SDCLK at 120 MHz: BCLKA = PLL2Q (480 MHz) / 4. Needs a 24 MHz
    /// crystal. (133 MHz would break the SDRAM interface's 7.52 ns minimum cycle, Table 62.49,
    /// and leave no read-timing margin.)
    pub const fn pll_1ghz_sdram(mosc: Hertz) -> Self {
        let mut c = Self::pll_1ghz_usb(mosc);
        c.bclka = Some(Bclka {
            src: BclkaSrc::Pll2Q,
            div: BclkaDiv::Div4,
        });
        c
    }

    /// CPUCLK0 at 1 GHz from a crystal: MOSC / 3 × 250 = 2 GHz VCO, PLL1P = VCO / 2.
    /// CPUCLK1, ICLK, MRICLK, PCLKD and PCLKE at 250 MHz; MRPCLK, PCLKA, PCLKC and BCLK at
    /// 125 MHz; PCLKB at 62.5 MHz. Assumes a 24 MHz crystal for those numbers (the EK-RA8M2's);
    /// [`plan`] rejects a crystal that puts the PLL out of range.
    pub const fn pll_1ghz(mosc: Hertz) -> Self {
        Self {
            mosc: Some(mosc),
            pll2: None,
            bclka: None,
            pll1: Some(Pll {
                div: PllDiv::Div3,
                mul: 250,
                frac: PllFrac::None,
                p: PllOutDiv::Div2,
                q: PllQrDiv::Div6,
                r: PllQrDiv::Div6,
            }),
            sys: SysClkSrc::Pll1P,
            div: Dividers {
                cpu0: ClkDiv::Div1,
                cpu1: ClkDiv::Div4,
                iclk: ClkDiv::Div4,
                mriclk: ClkDiv::Div4,
                mrpclk: ClkDiv::Div8,
                pclka: ClkDiv::Div8,
                pclkb: ClkDiv::Div16,
                pclkc: ClkDiv::Div8,
                pclkd: ClkDiv::Div4,
                pclke: ClkDiv::Div4,
                bclk: ClkDiv::Div8,
            },
            voltage: VoltageScale::Vscr1,
        }
    }
}

/// The frequencies a [`Config`] produces. `repr(C)`: it is part of the state shared between the
/// cores' images.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Clocks {
    pub cpu0: Hertz,
    pub cpu1: Hertz,
    pub iclk: Hertz,
    pub mriclk: Hertz,
    pub mrpclk: Hertz,
    pub pclka: Hertz,
    pub pclkb: Hertz,
    pub pclkc: Hertz,
    pub pclkd: Hertz,
    pub pclke: Hertz,
    pub bclk: Hertz,
    /// PLL1's Q and R outputs (sources for OCTACLK and other peripheral clocks); 0 when PLL1 is
    /// off (plain `Hertz`, not `Option`: the shared state is valid all-zero).
    pub pll1q: Hertz,
    pub pll1r: Hertz,
    /// PLL2's outputs; 0 when PLL2 is off.
    pub pll2p: Hertz,
    pub pll2q: Hertz,
    pub pll2r: Hertz,
    /// The main oscillator; 0 when it's off.
    pub mosc: Hertz,
    /// BCLKA; 0 when off (SDCLK then runs from BCLK).
    pub bclka: Hertz,
}

/// Why a [`Config`] was rejected.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ConfigError {
    /// PLL1's VCO is outside 960–2400 MHz.
    VcoOutOfRange,
    /// PLL2's VCO is outside 960–2400 MHz.
    Pll2VcoOutOfRange,
    /// PLL1's input after PLIDIV is outside 8–24 MHz.
    PllInputOutOfRange,
    /// A clock is above its group A limit.
    ClockTooFast { clock: &'static str, hz: u32 },
    /// CPUCLK0 above 600 MHz needs `VoltageScale::Vscr1`.
    NeedsVscr1,
    /// A 3/6/12/24 division is mixed with a 2/4/8/16/32/64 division.
    MixedDivisions,
    /// The system clock (or PLL1) source isn't configured.
    NoSource,
    /// The main oscillator frequency is outside 8–48 MHz.
    MoscOutOfRange,
    /// Clocks `a` and `b` break a frequency ratio rule: `a` must be an integer multiple of `b`
    /// (`a:b = N:1`), `a` must be at least `b`, or (MRICLK:MRPCLK) the ratio is above 5.
    BadRatio { a: &'static str, b: &'static str },
}

const MHZ: u64 = 1_000_000;
const VCO_MIN: u64 = 960 * MHZ;
const VCO_MAX: u64 = 2400 * MHZ;
const PLL_IN_MIN: u64 = 8 * MHZ;
const PLL_IN_MAX: u64 = 24 * MHZ;
const PLL1P_MAX: u64 = 1000 * MHZ;
/// PLL1 Q and R outputs (Table 9.1): up to 1200 MHz. (Their 106.6 MHz floor is VCO / 9 at the
/// lowest VCO, so it can't be broken.)
const PLL1QR_MAX: u64 = 1200 * MHZ;
/// Main oscillator range (Table 9.1).
const MOSC_MIN: u64 = 8 * MHZ;
const MOSC_MAX: u64 = 48 * MHZ;
const CPU0_MAX_VSCR2: u32 = 600_000_000;

/// The PLL1 VCO frequency in Hz, checked.
pub(crate) fn pll1_vco(mosc: Hertz, pll: &Pll) -> Result<u64, ConfigError> {
    let input = mosc.0 as u64 / pll.div.divisor() as u64;
    if !(PLL_IN_MIN..=PLL_IN_MAX).contains(&input) {
        return Err(ConfigError::PllInputOutOfRange);
    }
    let vco = input * (pll.mul as u64 * 6 + pll.frac.sixths()) / 6;
    if !(VCO_MIN..=VCO_MAX).contains(&vco) {
        return Err(ConfigError::VcoOutOfRange);
    }
    Ok(vco)
}

/// The divider ratio rules (User's Manual, clock generation circuit: SCKDIVCR notes 1–7,
/// SCKDIVCR2 notes 1–3, and the "Restrictions on setting clock frequency" note; MRAM: MRCFREQ).
/// All clocks share one source, so the rules are checked on the divisors.
fn check_ratios(d: &Dividers) -> Result<(), ConfigError> {
    let n = |c: ClkDiv| c.divisor();
    // a:b = N:1 — a's divisor divides b's.
    let n_to_1 = |a: (&'static str, ClkDiv), b: (&'static str, ClkDiv)| {
        if n(b.1) % n(a.1) == 0 {
            Ok(())
        } else {
            Err(ConfigError::BadRatio { a: a.0, b: b.0 })
        }
    };
    // a:b = N:1 or 1:N.
    let either = |a: (&'static str, ClkDiv), b: (&'static str, ClkDiv)| {
        n_to_1(a, b)
            .or_else(|_| n_to_1(b, a))
            .map_err(|_| ConfigError::BadRatio { a: a.0, b: b.0 })
    };
    let cpu0 = ("cpu0", d.cpu0);
    let cpu1 = ("cpu1", d.cpu1);
    let iclk = ("iclk", d.iclk);
    let mriclk = ("mriclk", d.mriclk);
    let mrpclk = ("mrpclk", d.mrpclk);
    let pclka = ("pclka", d.pclka);
    let pclkb = ("pclkb", d.pclkb);
    let pclkd = ("pclkd", d.pclkd);

    n_to_1(cpu0, iclk)?;
    n_to_1(cpu1, iclk)?;
    n_to_1(mriclk, iclk)?;
    n_to_1(cpu0, mriclk)?;
    n_to_1(cpu1, mriclk)?;
    n_to_1(iclk, mrpclk)?;
    n_to_1(iclk, ("bclk", d.bclk))?;
    n_to_1(iclk, pclka)?;
    n_to_1(iclk, pclkb)?;
    either(iclk, ("pclkc", d.pclkc))?;
    either(iclk, pclkd)?;
    either(iclk, ("pclke", d.pclke))?;
    // PCLKD >= PCLKA >= PCLKB.
    if n(d.pclkd) > n(d.pclka) {
        return Err(ConfigError::BadRatio { a: pclkd.0, b: pclka.0 });
    }
    if n(d.pclka) > n(d.pclkb) {
        return Err(ConfigError::BadRatio { a: pclka.0, b: pclkb.0 });
    }
    // Code MRAM : extra MRAM frequency at most 5.
    if n(d.mrpclk) > 5 * n(d.mriclk) {
        return Err(ConfigError::BadRatio {
            a: mriclk.0,
            b: mrpclk.0,
        });
    }
    Ok(())
}

/// Work out the clock tree for `config`, or say why it's impossible. Touches no registers.
pub fn plan(config: &Config) -> Result<Clocks, ConfigError> {
    if let Some(mosc) = config.mosc {
        if !(MOSC_MIN..=MOSC_MAX).contains(&(mosc.0 as u64)) {
            return Err(ConfigError::MoscOutOfRange);
        }
    }
    let sys: u64 = match config.sys {
        SysClkSrc::Moco => MOCO.0 as u64,
        SysClkSrc::Mosc => config.mosc.ok_or(ConfigError::NoSource)?.0 as u64,
        SysClkSrc::Pll1P => {
            let (mosc, pll) = config.mosc.zip(config.pll1).ok_or(ConfigError::NoSource)?;
            let p = pll1_vco(mosc, &pll)? / pll.p.divisor() as u64;
            if p > PLL1P_MAX {
                return Err(ConfigError::ClockTooFast {
                    clock: "pll1p",
                    hz: p as u32,
                });
            }
            p
        }
    };
    // A PLL that is configured but not selected must still be valid, outputs included.
    let mut qr = [Hertz(0), Hertz(0)];
    if let (Some(mosc), Some(pll)) = (config.mosc, config.pll1) {
        let vco = pll1_vco(mosc, &pll)?;
        for (i, (clock, div)) in [("pll1q", pll.q), ("pll1r", pll.r)].into_iter().enumerate() {
            let hz = vco * 2 / div.twice_divisor();
            if hz > PLL1QR_MAX {
                return Err(ConfigError::ClockTooFast { clock, hz: hz as u32 });
            }
            qr[i] = Hertz(hz as u32);
        }
    } else if config.pll1.is_some() {
        return Err(ConfigError::NoSource);
    }

    let mut pll2 = [Hertz(0); 3];
    if let Some(pll) = config.pll2 {
        let mosc = config.mosc.ok_or(ConfigError::NoSource)?;
        let vco = pll1_vco(mosc, &pll).map_err(|e| match e {
            ConfigError::VcoOutOfRange => ConfigError::Pll2VcoOutOfRange,
            e => e,
        })?;
        let outs = [
            ("pll2p", vco / pll.p.divisor() as u64, PLL1QR_MAX),
            ("pll2q", vco * 2 / pll.q.twice_divisor(), PLL1QR_MAX),
            ("pll2r", vco * 2 / pll.r.twice_divisor(), PLL1QR_MAX),
        ];
        for (i, (clock, hz, max)) in outs.into_iter().enumerate() {
            if hz > max {
                return Err(ConfigError::ClockTooFast { clock, hz: hz as u32 });
            }
            pll2[i] = Hertz(hz as u32);
        }
    }

    let bclka = match config.bclka {
        None => Hertz(0),
        Some(b) => {
            let src: u64 = match b.src {
                BclkaSrc::Moco => MOCO.0 as u64,
                BclkaSrc::Pll1P if config.pll1.is_some() => {
                    let (mosc, pll) = config.mosc.zip(config.pll1).ok_or(ConfigError::NoSource)?;
                    pll1_vco(mosc, &pll)? / pll.p.divisor() as u64
                }
                BclkaSrc::Pll1Q if config.pll1.is_some() => qr[0].0 as u64,
                BclkaSrc::Pll1R if config.pll1.is_some() => qr[1].0 as u64,
                BclkaSrc::Pll2P if config.pll2.is_some() => pll2[0].0 as u64,
                BclkaSrc::Pll2Q if config.pll2.is_some() => pll2[1].0 as u64,
                BclkaSrc::Pll2R if config.pll2.is_some() => pll2[2].0 as u64,
                _ => return Err(ConfigError::NoSource),
            };
            if src > BCLKA_SRC_MAX {
                return Err(ConfigError::ClockTooFast {
                    clock: "bclka source",
                    hz: src as u32,
                });
            }
            let hz = src / b.div.divisor() as u64;
            if hz > BCLKA_MAX {
                return Err(ConfigError::ClockTooFast {
                    clock: "bclka",
                    hz: hz as u32,
                });
            }
            Hertz(hz as u32)
        }
    };

    let divs = config.div.iter();
    if divs.iter().any(|d| d.is_ternary()) && divs.iter().any(|d| d.is_binary()) {
        return Err(ConfigError::MixedDivisions);
    }

    let f = |d: ClkDiv| Hertz((sys / d.divisor() as u64) as u32);
    let d = &config.div;
    let clocks = Clocks {
        cpu0: f(d.cpu0),
        cpu1: f(d.cpu1),
        iclk: f(d.iclk),
        mriclk: f(d.mriclk),
        mrpclk: f(d.mrpclk),
        pclka: f(d.pclka),
        pclkb: f(d.pclkb),
        pclkc: f(d.pclkc),
        pclkd: f(d.pclkd),
        pclke: f(d.pclke),
        bclk: f(d.bclk),
        pll1q: qr[0],
        pll1r: qr[1],
        pll2p: pll2[0],
        pll2q: pll2[1],
        pll2r: pll2[2],
        mosc: config.mosc.unwrap_or(Hertz(0)),
        bclka,
    };

    if config.voltage == VoltageScale::Vscr2 && clocks.cpu0.0 > CPU0_MAX_VSCR2 {
        return Err(ConfigError::NeedsVscr1);
    }

    // Group A limits (RA8M2 User's Manual, clock generation circuit specifications).
    let limits = [
        ("cpu0", clocks.cpu0, Hertz::mhz(1000)),
        ("cpu1", clocks.cpu1, Hertz::mhz(250)),
        ("iclk", clocks.iclk, Hertz::mhz(250)),
        ("mriclk", clocks.mriclk, Hertz::mhz(250)),
        ("mrpclk", clocks.mrpclk, Hertz::mhz(125)),
        ("pclka", clocks.pclka, Hertz::mhz(125)),
        ("pclkb", clocks.pclkb, Hertz::khz(62_500)),
        ("pclkc", clocks.pclkc, Hertz::mhz(125)),
        ("pclkd", clocks.pclkd, Hertz::mhz(250)),
        ("pclke", clocks.pclke, Hertz::mhz(250)),
        ("bclk", clocks.bclk, Hertz::mhz(125)),
    ];
    for (clock, hz, max) in limits {
        if hz > max {
            return Err(ConfigError::ClockTooFast { clock, hz: hz.0 });
        }
    }
    // 9.10.9: SDCLK no faster than ICLK.
    if clocks.bclka > clocks.iclk {
        return Err(ConfigError::BadRatio { a: "iclk", b: "bclka" });
    }
    check_ratios(&config.div)?;

    Ok(clocks)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::time::Hertz;

    const MHZ: u32 = 1_000_000;

    #[test]
    fn pll_1ghz_sdram_plans_120mhz() {
        // PLL2 as for USB (VCO 1920 MHz): BCLKA = PLL2Q (480 MHz) / 4 = 120 MHz, under the SDRAM
        // interface's tSDcyc ≥ 7.52 ns (Table 62.49); the USB clocks unchanged.
        let c = plan(&Config::pll_1ghz_sdram(Hertz::mhz(24))).unwrap();
        assert_eq!(c.pll2q, Hertz(480_000_000));
        assert_eq!(c.bclka, Hertz(120_000_000));
        assert_eq!(Config::pll_1ghz_sdram(Hertz::mhz(24)).pll2, Some(Pll::usb_24mhz()));
        // PLL1 and the system clocks as pll_1ghz.
        let base = plan(&Config::pll_1ghz(Hertz::mhz(24))).unwrap();
        assert_eq!(
            (c.cpu0, c.bclk, c.pll1q, c.pll1r),
            (base.cpu0, base.bclk, base.pll1q, base.pll1r)
        );
        assert_eq!(base.bclka, Hertz(0));
    }

    #[test]
    fn bclka_limits() {
        let mut c = Config::pll_1ghz_sdram(Hertz::mhz(24));
        // 133.33 MHz (PLL2 VCO 2400 MHz, R /9, BCLKA /2) is 7.50 ns: under tSDcyc's 7.52 ns floor
        // (Table 62.49), though Table 9.2 rounds the limit to "133 MHz".
        c.pll2 = Some(Pll {
            mul: 100,
            q: PllQrDiv::Div5,
            r: PllQrDiv::Div9,
            ..Pll::usb_24mhz()
        });
        c.bclka = Some(Bclka {
            src: BclkaSrc::Pll2R,
            div: BclkaDiv::Div2,
        });
        assert_eq!(
            plan(&c),
            Err(ConfigError::ClockTooFast {
                clock: "bclka",
                hz: 133_333_333
            })
        );
        // A source that isn't running (PLL2 off).
        let mut off = Config::pll_1ghz(Hertz::mhz(24));
        off.bclka = Some(Bclka {
            src: BclkaSrc::Pll2R,
            div: BclkaDiv::Div2,
        });
        assert_eq!(plan(&off), Err(ConfigError::NoSource));
        // A source over BCLKA's 800 MHz input limit (PLL1P = 1 GHz).
        c.bclka = Some(Bclka {
            src: BclkaSrc::Pll1P,
            div: BclkaDiv::Div8,
        });
        assert_eq!(
            plan(&c),
            Err(ConfigError::ClockTooFast {
                clock: "bclka source",
                hz: 1_000_000_000
            })
        );
        // MOCO / 1: fine.
        c.bclka = Some(Bclka {
            src: BclkaSrc::Moco,
            div: BclkaDiv::Div1,
        });
        assert_eq!(plan(&c).unwrap().bclka, Hertz::mhz(8));
    }

    #[test]
    fn bclka_not_above_iclk() {
        // 9.10.9: SDCLK no faster than ICLK. ICLK = 1 GHz / 16 = 62.5 MHz < BCLKA 120 MHz.
        let mut c = Config::pll_1ghz_sdram(Hertz::mhz(24));
        c.div.iclk = ClkDiv::Div16;
        assert_eq!(plan(&c), Err(ConfigError::BadRatio { a: "iclk", b: "bclka" }));
    }


    #[test]
    fn pll_1ghz_from_24mhz() {
        let c = plan(&Config::pll_1ghz(Hertz::mhz(24))).unwrap();
        assert_eq!(c.cpu0, Hertz(1_000_000_000));
        assert_eq!(c.cpu1, Hertz(250 * MHZ));
        assert_eq!(c.iclk, Hertz(250 * MHZ));
        assert_eq!(c.mriclk, Hertz(250 * MHZ));
        assert_eq!(c.mrpclk, Hertz(125 * MHZ));
        assert_eq!(c.pclka, Hertz(125 * MHZ));
        assert_eq!(c.pclkb, Hertz(62_500_000));
        assert_eq!(c.pclkc, Hertz(125 * MHZ));
        assert_eq!(c.pclkd, Hertz(250 * MHZ));
        assert_eq!(c.pclke, Hertz(250 * MHZ));
        assert_eq!(c.bclk, Hertz(125 * MHZ));
        // PLL1Q and PLL1R: the 2 GHz VCO / 6 (OCTACLK's source).
        assert_eq!(c.pll1q, Hertz(333_333_333));
        assert_eq!(c.pll1r, Hertz(333_333_333));
    }

    #[test]
    fn pll2_for_usb() {
        // MOSC 24 MHz /1 × 80 = 1920 MHz VCO; Q /4 = 480 MHz (USBCLK /10 = 48 MHz).
        let c = plan(&Config::pll_1ghz_usb(Hertz::mhz(24))).unwrap();
        assert_eq!(c.pll2q, Hertz(480 * MHZ));
        assert_eq!(c.cpu0, Hertz(1_000_000_000));
        assert_eq!(plan(&Config::pll_1ghz(Hertz::mhz(24))).unwrap().pll2q, Hertz(0));
        let mut cfg = Config::pll_1ghz_usb(Hertz::mhz(24));
        cfg.pll2.as_mut().unwrap().mul = 120; // 2880 MHz VCO
        assert_eq!(plan(&cfg), Err(ConfigError::Pll2VcoOutOfRange));
        let mut cfg = Config::pll_1ghz_usb(Hertz::mhz(24));
        cfg.pll2.as_mut().unwrap().q = PllQrDiv::Div1_5; // 1280 MHz Q
        assert!(matches!(
            plan(&cfg),
            Err(ConfigError::ClockTooFast { clock: "pll2q", .. })
        ));
    }

    #[test]
    fn reset_config_is_moco_8mhz() {
        let c = plan(&Config::default()).unwrap();
        let all = [
            c.cpu0, c.cpu1, c.iclk, c.mriclk, c.mrpclk, c.pclka, c.pclkb, c.pclkc, c.pclkd, c.pclke, c.bclk,
        ];
        assert!(all.iter().all(|&f| f == Hertz(8 * MHZ)), "{all:?}");
        assert_eq!(c.pll1q, Hertz(0));
    }

    #[test]
    fn rejects_vco_out_of_range() {
        let mut cfg = Config::pll_1ghz(Hertz::mhz(24));
        cfg.pll1.as_mut().unwrap().mul = 100; // 24 MHz / 3 × 100 = 800 MHz VCO
        assert_eq!(plan(&cfg), Err(ConfigError::VcoOutOfRange));
    }

    #[test]
    fn rejects_cpu0_over_600_on_vscr2() {
        let mut cfg = Config::pll_1ghz(Hertz::mhz(24));
        cfg.voltage = VoltageScale::Vscr2;
        assert_eq!(plan(&cfg), Err(ConfigError::NeedsVscr1));
    }

    #[test]
    fn rejects_mixed_divisions() {
        let mut cfg = Config::pll_1ghz(Hertz::mhz(24));
        cfg.div.iclk = ClkDiv::Div3;
        cfg.div.pclka = ClkDiv::Div4;
        assert_eq!(plan(&cfg), Err(ConfigError::MixedDivisions));
    }

    #[test]
    fn rejects_iclk_over_250() {
        let mut cfg = Config::pll_1ghz(Hertz::mhz(24));
        cfg.div.iclk = ClkDiv::Div2;
        assert!(matches!(
            plan(&cfg),
            Err(ConfigError::ClockTooFast { clock: "iclk", .. })
        ));
    }

    // Ratio rules (User's Manual, SCKDIVCR / SCKDIVCR2 notes; MRAM, MRCFREQ): the hardware
    // ignores a divider write that breaks them, so `plan` must refuse first.

    #[test]
    fn rejects_iclk_slower_than_pclka() {
        let mut cfg = Config::default();
        cfg.div.iclk = ClkDiv::Div4; // ICLK 2 MHz : PCLKA 8 MHz = 1:4
        cfg.div.mrpclk = ClkDiv::Div4;
        cfg.div.bclk = ClkDiv::Div4;
        assert!(matches!(
            plan(&cfg),
            Err(ConfigError::BadRatio { a: "iclk", b: "pclka" })
        ));
    }

    #[test]
    fn rejects_cpu0_slower_than_iclk() {
        let mut cfg = Config::pll_1ghz(Hertz::mhz(24));
        cfg.div.cpu0 = ClkDiv::Div8;
        cfg.div.cpu1 = ClkDiv::Div8;
        cfg.div.mriclk = ClkDiv::Div8;
        assert!(matches!(
            plan(&cfg),
            Err(ConfigError::BadRatio { a: "cpu0", b: "iclk" })
        ));
    }

    #[test]
    fn rejects_mriclk_over_5x_mrpclk() {
        let mut cfg = Config::pll_1ghz(Hertz::mhz(24));
        cfg.div.mrpclk = ClkDiv::Div64; // MRICLK 250 MHz : MRPCLK 15.6 MHz = 16
        assert!(matches!(
            plan(&cfg),
            Err(ConfigError::BadRatio {
                a: "mriclk",
                b: "mrpclk"
            })
        ));
    }

    #[test]
    fn rejects_pclka_faster_than_pclkd() {
        let mut cfg = Config::pll_1ghz(Hertz::mhz(24));
        cfg.div.pclkd = ClkDiv::Div16; // PCLKD 62.5 MHz < PCLKA 125 MHz
        assert!(matches!(
            plan(&cfg),
            Err(ConfigError::BadRatio { a: "pclkd", b: "pclka" })
        ));
    }

    #[test]
    fn rejects_mosc_out_of_range() {
        // The main oscillator runs from 8 to 48 MHz (Table 9.1).
        let mut cfg = Config::default();
        cfg.mosc = Some(Hertz::mhz(4));
        cfg.sys = SysClkSrc::Mosc;
        assert_eq!(plan(&cfg), Err(ConfigError::MoscOutOfRange));
        cfg.mosc = Some(Hertz::mhz(50));
        assert_eq!(plan(&cfg), Err(ConfigError::MoscOutOfRange));
    }

    #[test]
    fn rejects_pll_q_over_1200() {
        // PLL1Q and PLL1R run up to 1200 MHz (Table 9.1): 2 GHz / 1.5 is too fast.
        let mut cfg = Config::pll_1ghz(Hertz::mhz(24));
        cfg.pll1.as_mut().unwrap().q = PllQrDiv::Div1_5;
        assert!(matches!(
            plan(&cfg),
            Err(ConfigError::ClockTooFast { clock: "pll1q", .. })
        ));
    }

    #[test]
    fn pll_q_r_dividers_encode() {
        // PLLCCR2.PLODIVQ/R (9.2.7): divisor - 1 for 2..9, and 9 for 1.5.
        assert_eq!(PllQrDiv::Div1_5.bits(), 9);
        assert_eq!(PllQrDiv::Div5.bits(), 4);
        assert_eq!(PllQrDiv::Div9.bits(), 8);
    }
}

//! The clock registers' values, built from the plan by pure functions so host tests can pin them
//! (`ra8m2.rs`, which writes them, is target-only).

use super::plan::{Bclka, Dividers, Pll};
use crate::pac::mram::regs as mram_regs;
use crate::pac::sram::regs as sram_regs;
use crate::pac::sysc::regs as sysc_regs;

/// PRCR_S: key 0xA5, PRC0 (clock generation) and PRC1 (low power, VSCR) set or cleared.
pub(crate) fn prcr(unlock: bool) -> sysc_regs::PrcrS {
    let mut v = sysc_regs::PrcrS(0);
    v.set_prkey(0xA5);
    v.set_prc0(unlock);
    v.set_prc1(unlock);
    v
}

/// SRAMPRCR_S: key 0xA5 (KW), PR (writes to SRAMWTSC) set or cleared.
pub(crate) fn sramprcr(unlock: bool) -> sram_regs::SramprcrS {
    let mut v = sram_regs::SramprcrS(0);
    v.set_kw(0xA5);
    v.set_pr(unlock);
    v
}

/// MOMCR: MODRV0 (3:1) drive for the crystal frequency; bit 4 must be written 1; MOSEL = 0, a
/// resonator (9.2.28). 24 MHz on the EK-RA8M2 gives 0x1A.
pub(crate) fn momcr(mosc_hz: u32) -> sysc_regs::Momcr {
    let mut v = sysc_regs::Momcr(0);
    v.set_modrv0(match mosc_hz {
        0..=8_000_000 => 0b000,
        8_000_001..=23_999_999 => 0b011,
        _ => 0b101,
    });
    v.set_rsv4(true);
    v.set_mosel(false);
    v
}

/// PLLCCR: PLLMUL = mul − 1, PLLMULNF, PLIDIV, PLSRCSEL = 0 (MOSC) (9.2.6).
pub(crate) fn pllccr(pll: &Pll) -> sysc_regs::Pllccr {
    let mut v = sysc_regs::Pllccr(0);
    v.set_pllmul(pll.mul - 1);
    v.set_pllmulnf(pll.frac.bits());
    v.set_plidiv(pll.div.bits());
    v.set_plsrcsel(false);
    v
}

/// PLLCCR2: PLODIVP, Q, R (9.2.7).
pub(crate) fn pllccr2(pll: &Pll) -> sysc_regs::Pllccr2 {
    let mut v = sysc_regs::Pllccr2(0);
    v.set_plodivp(pll.p.bits());
    v.set_plodivq(pll.q.bits());
    v.set_plodivr(pll.r.bits());
    v
}

/// PLL2CCR / PLL2CCR2: PLL1's layout (9.2.9–9.2.10), PL2SRCSEL = 0 (MOSC).
pub(crate) fn pll2ccr(pll: &Pll) -> sysc_regs::Pll2ccr {
    let mut v = sysc_regs::Pll2ccr(0);
    v.set_pll2mul(pll.mul - 1);
    v.set_pll2mulnf(pll.frac.bits());
    v.set_pl2idiv(pll.div.bits());
    v.set_pl2srcsel(false);
    v
}
pub(crate) fn pll2ccr2(pll: &Pll) -> sysc_regs::Pll2ccr2 {
    let mut v = sysc_regs::Pll2ccr2(0);
    v.set_pl2odivp(pll.p.bits());
    v.set_pl2odivq(pll.q.bits());
    v.set_pl2odivr(pll.r.bits());
    v
}

/// SCKDIVCR (9.2.1): the peripheral, bus, system and MRAM-peripheral dividers.
pub(crate) fn sckdivcr(d: &Dividers) -> sysc_regs::Sckdivcr {
    let mut v = sysc_regs::Sckdivcr(0);
    v.set_pckd(d.pclkd.bits());
    v.set_pckc(d.pclkc.bits());
    v.set_pckb(d.pclkb.bits());
    v.set_pcka(d.pclka.bits());
    v.set_bck(d.bclk.bits());
    v.set_pcke(d.pclke.bits());
    v.set_ick(d.iclk.bits());
    v.set_mrpck(d.mrpclk.bits());
    v
}

/// SCKDIVCR2: CPUCK0, CPUCK1, MRICK, and bits 11:8 (MRICKMIRROR) equal to MRICK.
pub(crate) fn sckdivcr2(d: &Dividers) -> sysc_regs::Sckdivcr2 {
    let mut v = sysc_regs::Sckdivcr2(0);
    v.set_cpuck0(d.cpu0.bits());
    v.set_cpuck1(d.cpu1.bits());
    v.set_mrick(d.mriclk.bits());
    v.set_mrickmirror(d.mriclk.bits());
    v
}

/// MRCFREQ / MREFREQ: the MRAM clocks in MHz with the write keys 0x1E / 0xE1 (59.5.2–3).
pub(crate) fn mrcfreq(mhz: u32) -> mram_regs::Mrcfreq {
    let mut v = mram_regs::Mrcfreq(0);
    v.set_key(0x1E);
    v.set_mrcmhz(mhz as u16);
    v
}
pub(crate) fn mrefreq(mhz: u32) -> mram_regs::Mrefreq {
    let mut v = mram_regs::Mrefreq(0);
    v.set_key(0xE1);
    v.set_mremhz(mhz as u8);
    v
}

/// BCKACR (9.2.62): BCLKA's source, no switch request.
pub(crate) fn bckacr(b: Bclka) -> sysc_regs::Bckacr {
    let mut v = sysc_regs::Bckacr(0);
    v.set_bckacksel(b.src.code());
    v
}

/// BCKADIVCR (9.2.58): BCLKA's division.
pub(crate) fn bckadivcr(b: Bclka) -> sysc_regs::Bckadivcr {
    let mut v = sysc_regs::Bckadivcr(0);
    v.set_bckackdiv(b.div.code());
    v
}

/// BCKCR (9.2.12) with BCLKA selected (EBCKASEL = 1) for the external bus, EBCLK and SDCLK;
/// BCLKDIV = 0.
pub(crate) fn bckcr_async() -> sysc_regs::Bckcr {
    let mut v = sysc_regs::Bckcr(0);
    v.set_ebckasel(true);
    v
}

/// Whether BCLKA may be switched: not while SDRAM access is on (SDCCR.EXENB): the switch stops
/// SDCLK (9.2.62 step 1) and with it refresh.
pub(crate) const fn may_switch_bclka(sdram_enabled: bool) -> bool {
    !sdram_enabled
}

#[cfg(test)]
mod tests {

    #[test]
    fn bclka_values() {
        use crate::rcc::{Bclka, BclkaDiv, BclkaSrc};
        // BCKACR.BCKACKSEL (9.2.62): PLL2R 1010; BCKADIVCR.BCKACKDIV (9.2.58): /2 = 0b0001;
        // BCKCR.EBCKASEL (9.2.12) = 1: BCLKA for the external bus, EBCLK and SDCLK.
        let b = Bclka {
            src: BclkaSrc::Pll2R,
            div: BclkaDiv::Div2,
        };
        assert_eq!(bckacr(b).0, 0b1010);
        assert_eq!(bckadivcr(b).0, 0b0001);
        assert_eq!(bckcr_async().0, 1 << 7);
        let codes = [
            (BclkaDiv::Div1, 0b0000),
            (BclkaDiv::Div2, 0b0001),
            (BclkaDiv::Div4, 0b0010),
            (BclkaDiv::Div6, 0b0011),
            (BclkaDiv::Div8, 0b0100),
            (BclkaDiv::Div10, 0b0111),
            (BclkaDiv::Div16, 0b1000),
            (BclkaDiv::Div32, 0b1001),
        ];
        for (d, code) in codes {
            assert_eq!(
                bckadivcr(Bclka {
                    src: BclkaSrc::Moco,
                    div: d
                })
                .0,
                code,
                "{d:?}"
            );
        }
        let srcs = [
            (BclkaSrc::Moco, 0b0001),
            (BclkaSrc::Pll1P, 0b0101),
            (BclkaSrc::Pll2P, 0b0110),
            (BclkaSrc::Pll1Q, 0b0111),
            (BclkaSrc::Pll1R, 0b1000),
            (BclkaSrc::Pll2Q, 0b1001),
            (BclkaSrc::Pll2R, 0b1010),
        ];
        for (s, code) in srcs {
            assert_eq!(
                bckacr(Bclka {
                    src: s,
                    div: BclkaDiv::Div1
                })
                .0,
                code,
                "{s:?}"
            );
        }
    }

    #[test]
    fn no_bclka_switch_while_sdram_on() {
        assert!(may_switch_bclka(false));
        assert!(!may_switch_bclka(true));
    }

    extern crate std;
    use super::*;
    use crate::rcc::Config;
    use crate::time::Hertz;

    // The values today's raw constant expressions produced (run once, written in as literals): the
    // field-built ones must equal them.
    #[test]
    fn register_values() {
        let c = Config::pll_1ghz_usb(Hertz::mhz(24));
        let (p1, p2) = (c.pll1.unwrap(), c.pll2.unwrap());
        assert_eq!(pllccr(&p1).0, 0xf902);
        assert_eq!(pllccr2(&p1).0, 0x551);
        assert_eq!(pll2ccr(&p2).0, 0x4f00);
        assert_eq!(pll2ccr2(&p2).0, 0x337);
        assert_eq!(sckdivcr(&c.div).0, 0x3223_3432);
        assert_eq!(sckdivcr2(&c.div).0, 0x2220);
        let d = Config::default();
        assert_eq!(sckdivcr(&d.div).0, 0);
        assert_eq!(sckdivcr2(&d.div).0, 0);
        assert_eq!(momcr(8_000_000).0, 0x10);
        assert_eq!(momcr(12_000_000).0, 0x16);
        assert_eq!(momcr(24_000_000).0, 0x1a);
        assert_eq!(momcr(48_000_000).0, 0x1a);
        assert_eq!(mrcfreq(250).0, 0x1e00_00fa);
        assert_eq!(mrefreq(125).0, 0xe100_007d);
        assert_eq!(prcr(true).0, 0xA503);
        assert_eq!(prcr(false).0, 0xA500);
        assert_eq!(sramprcr(true).0, 0xA501);
        assert_eq!(sramprcr(false).0, 0xA500);
    }
}

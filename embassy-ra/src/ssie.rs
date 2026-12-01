//! Serial Sound Interface Enhanced, SSIE (User's Manual section 46): SSIE0 as an I²S/TDM master.
//!
//! The master clock (AUDIO_MCK) is GPT channel 2's output, GTIOC2A, which SSIE takes internally
//! (SSICR.CKS = 1, Fig 46.4): GPT322 toggles it at PCLKD / (2 × (GTPR + 1)), and SSICR.CKDV divides
//! it down to the bit clock. With no audio oscillator the sample rate is the closest this gives,
//! and [`Ssie::sample_rate`] reports it.

use core::marker::PhantomData;

use embassy_hal_internal::Peri;

use crate::pac;
use crate::time::Hertz;

/// SSICR.CKDV codes 0x0–0xC and the bit-clock divisions they select (46.2.1).
pub(crate) const CKDV_DIV: [u32; 13] = [1, 2, 4, 8, 16, 32, 64, 128, 6, 12, 24, 48, 96];
/// The fastest bit clock: SSIBCK cycle ≥ 80 ns in master mode (Table 62, SSIE timing).
pub(crate) const MAX_BCK: u64 = 12_500_000;

/// A master-clock plan: GPT322's GTPR, SSICR.CKDV, and the sample rate they give.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ClockPlan {
    pub gtpr: u32,
    pub ckdv: u8,
    pub actual_fs: Hertz,
}

/// The plan whose sample rate is closest to `fs` for frames of `bits_per_frame` bits, with the bit
/// clock at most 12.5 MHz: BCK = PCLKD / (2 × (GTPR + 1)) / CKDV, fs = BCK / bits_per_frame. Ties go
/// to the smaller GTPR (the faster master clock). `Err(fs)` if no setting comes within 5 %.
pub(crate) fn clock_plan(pclkd: Hertz, fs: Hertz, bits_per_frame: u32) -> Result<ClockPlan, Hertz> {
    let p = pclkd.0 as u64;
    let want = fs.0 as u64;
    let mut best: Option<(u64, ClockPlan)> = None;
    for (code, &div) in CKDV_DIV.iter().enumerate() {
        let per_n = 2 * div as u64 * bits_per_frame as u64;
        // n = GTPR + 1 near p / (per_n × fs).
        let ideal = p / (per_n * want.max(1));
        for n in ideal.saturating_sub(1).max(1)..=ideal + 2 {
            if n - 1 > u32::MAX as u64 || p / (2 * n * div as u64) > MAX_BCK {
                continue;
            }
            let actual = p / (n * per_n);
            if actual == 0 {
                continue;
            }
            let err = actual.abs_diff(want);
            let plan = ClockPlan {
                gtpr: (n - 1) as u32,
                ckdv: code as u8,
                actual_fs: Hertz(actual as u32),
            };
            if best.is_none_or(|(e, b)| err < e || err == e && plan.gtpr < b.gtpr) {
                best = Some((err, plan));
            }
        }
    }
    // More than 5 % off (a rate the 12.5 MHz bit clock can't carry, or below one GPT period's
    // reach) counts as unreachable rather than a silently different rate.
    best.filter(|(e, _)| e * 20 <= want).map(|(_, p)| p).ok_or(fs)
}

// GPT32 registers (22.2): GTWP key, GTCR (CST, TPCS = PCLKD/1), GTUDDTYC up-counting, GTIOR.
const GTWP_UNLOCK: u32 = 0xA500;
const GTCR_CST: u32 = 1 << 0;
const GTUDDTYC_UP: u32 = 0b11;
/// GTIOR.GTIOA = 0b01100 (initial low, toggled at cycle end, retained at compare match, Table
/// 22.4), OAE (bit 8).
const GTIOR_TOGGLE_A: u32 = 0b01100 | 1 << 8;
/// MSTPCRE.MSTPE29: GPT2 (11.2).
const MSTPE_GPT2: u32 = 1 << 29;

/// GPT322 toggling GTIOC2A as SSIE's master clock.
pub(crate) struct AudioClock<'d> {
    _p: PhantomData<&'d ()>,
}

impl<'d> AudioClock<'d> {
    /// Start GPT322: saw-wave up-counting over GTPR + 1 PCLKD cycles, GTIOC2A toggled at each cycle
    /// end. No pin is routed: SSIE takes the signal internally.
    pub(crate) fn new(_gpt: Peri<'d, crate::peripherals::GPT322>, plan: &ClockPlan) -> Self {
        crate::claim::claim_or_panic(crate::claim::Resource::Peripheral(crate::peripheral_index::GPT322));
        crate::shared::modify_mstp(crate::shared::MstpReg::E, |v| v & !MSTPE_GPT2);
        let g = pac::GPT322;
        g.gtwp().write_value(pac::gpt32::regs::Gtwp(GTWP_UNLOCK));
        g.gtcr().write_value(pac::gpt32::regs::Gtcr(0));
        g.gtuddtyc().write_value(pac::gpt32::regs::Gtuddtyc(GTUDDTYC_UP));
        g.gtpr().write_value(pac::gpt32::regs::Gtpr(plan.gtpr));
        g.gtcnt().write_value(pac::gpt32::regs::Gtcnt(0));
        g.gtior().write_value(pac::gpt32::regs::Gtior(GTIOR_TOGGLE_A));
        g.gtcr().write_value(pac::gpt32::regs::Gtcr(GTCR_CST));
        Self { _p: PhantomData }
    }
}

impl Drop for AudioClock<'_> {
    fn drop(&mut self) {
        let g = pac::GPT322;
        g.gtcr().write_value(pac::gpt32::regs::Gtcr(0));
        g.gtior().write_value(pac::gpt32::regs::Gtior(0));
        crate::shared::modify_mstp(crate::shared::MstpReg::E, |v| v | MSTPE_GPT2);
        crate::claim::release_own(crate::claim::Resource::Peripheral(crate::peripheral_index::GPT322));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PCLKD: Hertz = Hertz(250_000_000);

    /// The rate a plan gives, from first principles.
    fn rate(p: &ClockPlan, bits: u32) -> u64 {
        PCLKD.0 as u64 / (2 * (p.gtpr as u64 + 1) * CKDV_DIV[p.ckdv as usize] as u64 * bits as u64)
    }

    fn err_ppm(actual: u32, want: u32) -> u64 {
        (actual as i64 - want as i64).unsigned_abs() * 1_000_000 / want as u64
    }

    #[test]
    fn audio_clock_48k() {
        let p = clock_plan(PCLKD, Hertz(48_000), 64).unwrap();
        assert!(err_ppm(p.actual_fs.0, 48_000) < 10_000, "{:?}", p);
        assert_eq!(p.actual_fs.0 as u64, rate(&p, 64));
    }

    #[test]
    fn audio_clock_44k1() {
        let p = clock_plan(PCLKD, Hertz(44_100), 64).unwrap();
        assert!(err_ppm(p.actual_fs.0, 44_100) < 10_000, "{:?}", p);
        assert_eq!(p.actual_fs.0 as u64, rate(&p, 64));
    }

    #[test]
    fn audio_clock_tdm8() {
        let p = clock_plan(PCLKD, Hertz(48_000), 256).unwrap();
        assert!(err_ppm(p.actual_fs.0, 48_000) < 20_000, "{:?}", p);
    }

    #[test]
    fn audio_clock_closest() {
        for fs in [8_000u32, 16_000, 32_000, 96_000] {
            let p = clock_plan(PCLKD, Hertz(fs), 64).unwrap();
            let best = err_ppm(p.actual_fs.0, fs);
            for (code, &div) in CKDV_DIV.iter().enumerate() {
                for n in 1..20_000u64 {
                    let bck = PCLKD.0 as u64 / (2 * n * div as u64);
                    if bck > MAX_BCK || div == 0 {
                        continue;
                    }
                    let a = (bck / 64) as u32;
                    assert!(
                        err_ppm(a, fs) >= best,
                        "{fs}: CKDV {code} n {n} gives {a}, plan {:?}",
                        p
                    );
                }
            }
        }
    }

    #[test]
    fn audio_clock_unreachable() {
        // A 64 MHz bit clock: above the 12.5 MHz limit (Table 62.x SSIE timing, tO ≥ 80 ns).
        assert_eq!(clock_plan(PCLKD, Hertz(1_000_000), 64), Err(Hertz(1_000_000)));
    }
}

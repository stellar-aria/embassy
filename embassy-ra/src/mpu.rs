//! A borrowed Armv8-M MPU region: a short window of Normal non-cacheable memory over a range the
//! default memory map makes cacheable (Armv8-M ARM B3.5, MPU_TYPE/CTRL/RNR/RBAR/RLAR/MAIR1 at
//! 0xE000_ED90–0xE000_EDC4).
#![cfg_attr(not(target_os = "none"), allow(dead_code))]

use cortex_m::asm::{dsb, isb};

const MPU_TYPE: *const u32 = 0xE000_ED90 as *const u32;
const MPU_CTRL: *mut u32 = 0xE000_ED94 as *mut u32;
const MPU_RNR: *mut u32 = 0xE000_ED98 as *mut u32;
const MPU_RBAR: *mut u32 = 0xE000_ED9C as *mut u32;
const MPU_RLAR: *mut u32 = 0xE000_EDA0 as *mut u32;
const MPU_MAIR1: *mut u32 = 0xE000_EDC4 as *mut u32;
const CTRL_ENABLE: u32 = 1 << 0;
const CTRL_PRIVDEFENA: u32 = 1 << 2;
/// MAIR attribute 7 (MAIR1 bits 31:24): Normal, outer and inner non-cacheable (0x44).
const ATTR7_NORMAL_NC: u32 = 0x44 << 24;

/// Run `f` with `[addr, addr + len)` (32-byte aligned outward) mapped Normal non-cacheable, RW
/// for privileged code, never executable, through the MPU's highest region, interrupts off.
/// Every MPU register touched is restored after; the range's cache lines are cleaned and
/// invalidated first so no cached copy shadows it. Privileged code only.
pub(crate) fn with_uncached<R>(addr: usize, len: usize, f: impl FnOnce() -> R) -> R {
    let start = addr & !31;
    let end = (addr + len).next_multiple_of(32);
    crate::cache::clean_invalidate(start, end - start);
    cortex_m::interrupt::free(|_| {
        // Safety: the MPU registers (privileged); each is put back before returning, with
        // interrupts off so nothing runs under the borrowed region.
        unsafe {
            let regions = (MPU_TYPE.read_volatile() >> 8) & 0xFF;
            assert!(regions > 0, "embassy-ra: no MPU regions");
            let (ctrl, rnr, mair1) = (
                MPU_CTRL.read_volatile(),
                MPU_RNR.read_volatile(),
                MPU_MAIR1.read_volatile(),
            );
            MPU_RNR.write_volatile(regions - 1);
            let (rbar, rlar) = (MPU_RBAR.read_volatile(), MPU_RLAR.read_volatile());
            MPU_CTRL.write_volatile(0);
            dsb();
            isb();
            MPU_MAIR1.write_volatile(mair1 & 0x00FF_FFFF | ATTR7_NORMAL_NC);
            // RBAR: BASE 31:5, SH 00, AP 00 (RW privileged), XN 1. RLAR: LIMIT 31:5, AttrIndx 7, EN.
            MPU_RBAR.write_volatile(start as u32 | 1);
            MPU_RLAR.write_volatile((end as u32 - 32) | 7 << 1 | 1);
            // Enabled with the default map for everything else (privileged).
            MPU_CTRL.write_volatile(ctrl | CTRL_ENABLE | if ctrl & CTRL_ENABLE == 0 { CTRL_PRIVDEFENA } else { 0 });
            dsb();
            isb();
            let r = f();
            dsb();
            MPU_CTRL.write_volatile(0);
            dsb();
            isb();
            MPU_RBAR.write_volatile(rbar);
            MPU_RLAR.write_volatile(rlar);
            MPU_MAIR1.write_volatile(mair1);
            MPU_RNR.write_volatile(rnr);
            MPU_CTRL.write_volatile(ctrl);
            dsb();
            isb();
            r
        }
    })
}

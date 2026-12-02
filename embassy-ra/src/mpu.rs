//! A borrowed Armv8-M MPU region: a short window of Normal non-cacheable memory over part of the
//! OSPI window (Armv8-M ARM B3.5, MPU_TYPE/CTRL/RNR/RBAR/RLAR/MAIR0/MAIR1 at 0xE000_ED90–0xE000_EDC4).
//!
//! The default memory map makes 0x8000_0000–0x9FFF_FFFF Normal write-through cacheable: stores
//! there would also update (and allocate into) the D-cache, and the controller's write combining
//! needs exactly the 64-bit stores the driver makes reach it, unmerged and uncached. So a program
//! through the map runs with the target mapped Normal non-cacheable for the few stores it takes.
//!
//! raw-reg-file: Arm core registers (Armv8-M MPU), not in the SVD.
#![cfg_attr(not(target_os = "none"), allow(dead_code))]

use cortex_m::asm::{dsb, isb};

const MPU_TYPE: *const u32 = 0xE000_ED90 as *const u32;
const MPU_CTRL: *mut u32 = 0xE000_ED94 as *mut u32;
const MPU_RNR: *mut u32 = 0xE000_ED98 as *mut u32;
const MPU_RBAR: *mut u32 = 0xE000_ED9C as *mut u32;
const MPU_RLAR: *mut u32 = 0xE000_EDA0 as *mut u32;
const MPU_MAIR: [*mut u32; 2] = [0xE000_EDC0 as *mut u32, 0xE000_EDC4 as *mut u32];
const CTRL_ENABLE: u32 = 1 << 0;
const CTRL_PRIVDEFENA: u32 = 1 << 2;
const RLAR_EN: u32 = 1 << 0;
/// MAIR encoding of Normal memory, outer and inner non-cacheable.
const NORMAL_NC: u32 = 0x44;
const MAX_REGIONS: usize = 32;

/// Region `n`'s RBAR and RLAR.
///
/// # Safety
///
/// Changes MPU_RNR.
unsafe fn region(n: u32) -> (u32, u32) {
    // Safety: the MPU's region registers.
    unsafe {
        MPU_RNR.write_volatile(n);
        (MPU_RBAR.read_volatile(), MPU_RLAR.read_volatile())
    }
}

/// Run `f` with `[addr, addr + len)` (32-byte aligned outward) mapped Normal non-cacheable, RW
/// for privileged code, never executable, interrupts off. The window uses a disabled MPU region
/// and a memory attribute no enabled region uses; enabled regions overlapping the range (an
/// application's XIP mapping of the OSPI window, say) are off for the window, since overlapping
/// regions fault under PMSAv8; everything else falls back to the default map (PRIVDEFENA) meanwhile.
/// Every MPU register touched is restored after. The range's cache lines are cleaned and
/// invalidated first so no cached copy shadows it.
///
/// Panics in unprivileged thread mode, with no MPU, with no free region, or with no free
/// attribute.
pub(crate) fn with_uncached<R>(addr: usize, len: usize, f: impl FnOnce() -> R) -> R {
    let unprivileged = cortex_m::register::control::read().npriv().is_unprivileged();
    let thread = matches!(
        cortex_m::peripheral::SCB::vect_active(),
        cortex_m::peripheral::scb::VectActive::ThreadMode
    );
    assert!(
        !(unprivileged && thread),
        "embassy-ra: OSPI programs need privileged code (they use the MPU)"
    );
    let start = (addr & !31) as u32;
    let end = (addr + len).next_multiple_of(32) as u32;
    // Safety: MPU_TYPE is read-only.
    let regions = ((unsafe { MPU_TYPE.read_volatile() } >> 8) & 0xFF).min(MAX_REGIONS as u32);
    assert!(regions > 0, "embassy-ra: OSPI programs with the D-cache on need an MPU");
    crate::cache::clean_invalidate(start as usize, (end - start) as usize);
    cortex_m::interrupt::free(|_| {
        // Safety: the MPU registers (privileged); each is put back before returning, with
        // interrupts off so nothing else runs under the changed map.
        unsafe {
            let (ctrl, rnr) = (MPU_CTRL.read_volatile(), MPU_RNR.read_volatile());
            let mair = [MPU_MAIR[0].read_volatile(), MPU_MAIR[1].read_volatile()];
            let mut saved = [(0u32, 0u32); MAX_REGIONS];
            for n in 0..regions {
                saved[n as usize] = region(n);
            }
            let enabled = |n: u32| saved[n as usize].1 & RLAR_EN != 0;
            let overlaps = |n: u32| {
                let (rbar, rlar) = saved[n as usize];
                (rbar & !31) < end && (rlar | 31) >= start
            };
            let free = (0..regions).rev().find(|&n| !enabled(n));
            let mut used = 0u8;
            for n in (0..regions).filter(|&n| enabled(n) && !overlaps(n)) {
                used |= 1 << ((saved[n as usize].1 >> 1) & 7);
            }
            let attr = (0..8u32).rev().find(|&a| used & (1 << a) == 0);
            let (Some(free), Some(attr)) = (free, attr) else {
                MPU_RNR.write_volatile(rnr);
                panic!("embassy-ra: OSPI programs need a free MPU region and memory attribute");
            };
            MPU_CTRL.write_volatile(0);
            dsb();
            isb();
            for n in (0..regions).filter(|&n| enabled(n) && overlaps(n)) {
                MPU_RNR.write_volatile(n);
                MPU_RLAR.write_volatile(saved[n as usize].1 & !RLAR_EN);
            }
            let (i, sh) = ((attr / 4) as usize, (attr % 4) * 8);
            MPU_MAIR[i].write_volatile(mair[i] & !(0xFF << sh) | NORMAL_NC << sh);
            // RBAR: BASE 31:5, SH 00, AP 00 (RW privileged), XN 1. RLAR: LIMIT 31:5, AttrIndx, EN.
            MPU_RNR.write_volatile(free);
            MPU_RBAR.write_volatile(start | 1);
            MPU_RLAR.write_volatile((end - 32) | attr << 1 | RLAR_EN);
            MPU_CTRL.write_volatile(ctrl | CTRL_ENABLE | CTRL_PRIVDEFENA);
            dsb();
            isb();
            let r = f();
            dsb();
            MPU_CTRL.write_volatile(0);
            dsb();
            isb();
            for n in 0..regions {
                let (rbar, rlar) = saved[n as usize];
                MPU_RNR.write_volatile(n);
                MPU_RBAR.write_volatile(rbar);
                MPU_RLAR.write_volatile(rlar);
            }
            MPU_MAIR[0].write_volatile(mair[0]);
            MPU_MAIR[1].write_volatile(mair[1]);
            MPU_RNR.write_volatile(rnr);
            MPU_CTRL.write_volatile(ctrl);
            dsb();
            isb();
            r
        }
    })
}

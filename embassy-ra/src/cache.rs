//! The M85's L1 caches, operated through the Armv8-M cache maintenance registers directly.
//!
//! The HAL can't use `cortex_m::Peripherals::steal()` for this: in cortex-m 0.7 it marks the core
//! peripherals taken, and the application's later `cortex_m::Peripherals::take()` returns `None`.
//! These functions touch only the registers they need (Armv8-M ARM, B11 "Cache maintenance",
//! System Control Space 0xE000_ED00 / 0xE000_EF50).
//!
//! The by-address operations always cover whole 32-byte lines: a range that doesn't start or end
//! on a line boundary includes the lines at its edges.
//!
//! raw-reg-file: Arm core registers (Armv8-M cache maintenance), not in the SVD.
// Host builds (unit tests) have no caller of most of these: the callers are target-only.
#![cfg_attr(not(target_os = "none"), allow(dead_code))]

use cortex_m::asm::{dsb, isb};

/// The M85's data and instruction cache line size.
pub(crate) const LINE: usize = 32;

const CCR: *mut u32 = 0xE000_ED14 as *mut u32;
const CCR_DC: u32 = 1 << 16;
const CCR_IC: u32 = 1 << 17;
const CCSIDR: *const u32 = 0xE000_ED80 as *const u32;
const CSSELR: *mut u32 = 0xE000_ED84 as *mut u32;
const ICIALLU: *mut u32 = 0xE000_EF50 as *mut u32;
const ICIMVAU: *mut u32 = 0xE000_EF58 as *mut u32;
const DCIMVAC: *mut u32 = 0xE000_EF5C as *mut u32;
const BPIALL: *mut u32 = 0xE000_EF78 as *mut u32;
const DCISW: *mut u32 = 0xE000_EF60 as *mut u32;
const DCCMVAC: *mut u32 = 0xE000_EF68 as *mut u32;
const DCCIMVAC: *mut u32 = 0xE000_EF70 as *mut u32;
const DCCISW: *mut u32 = 0xE000_EF74 as *mut u32;

fn ccr() -> u32 {
    // Safety: SCB.CCR, a 32-bit register.
    unsafe { CCR.read_volatile() }
}

pub(crate) fn dcache_enabled() -> bool {
    ccr() & CCR_DC != 0
}

pub(crate) fn icache_enabled() -> bool {
    ccr() & CCR_IC != 0
}

fn by_line(reg: *mut u32, addr: usize, len: usize) {
    if len == 0 {
        return;
    }
    let start = addr & !(LINE - 1);
    let end = (addr + len).next_multiple_of(LINE);
    dsb();
    for a in (start..end).step_by(LINE) {
        // Safety: a cache maintenance register; the operation affects only the cache.
        unsafe { reg.write_volatile(a as u32) };
    }
    dsb();
    isb();
}

/// Write the lines covering `[addr, addr + len)` back to memory.
pub(crate) fn clean(addr: usize, len: usize) {
    by_line(DCCMVAC, addr, len);
}

/// Write back and drop the lines covering `[addr, addr + len)`.
pub(crate) fn clean_invalidate(addr: usize, len: usize) {
    by_line(DCCIMVAC, addr, len);
}

/// Drop the lines covering `[addr, addr + len)` without writing them back.
///
/// # Safety
///
/// Dirty data in those lines, the edge lines' bytes outside the range included, is lost.
pub(crate) unsafe fn invalidate(addr: usize, len: usize) {
    by_line(DCIMVAC, addr, len);
}

/// Drop the instruction cache lines covering `[addr, addr + len)` and the branch predictor, so
/// code rewritten there is fetched afresh.
pub(crate) fn invalidate_icache(addr: usize, len: usize) {
    by_line(ICIMVAU, addr, len);
    // Safety: BPIALL, a write-only maintenance register.
    unsafe { BPIALL.write_volatile(0) };
    dsb();
    isb();
}

/// Every set and way of the L1 data cache, for an operation register (DCISW, DCCISW).
fn all_sets_ways(reg: *mut u32) {
    // Safety: CSSELR/CCSIDR select and describe the L1 data cache.
    let ccsidr = unsafe {
        CSSELR.write_volatile(0);
        dsb();
        CCSIDR.read_volatile()
    };
    let sets = (ccsidr >> 13) & 0x7FFF;
    let ways = (ccsidr >> 3) & 0x3FF;
    let way_shift = (ways as u32).leading_zeros().min(31);
    for set in 0..=sets {
        for way in 0..=ways {
            let v = (way << way_shift) | (set << 5);
            // Safety: a cache maintenance register.
            unsafe { reg.write_volatile(v) };
        }
    }
    dsb();
}

/// Write back and drop every line of the data cache (set/way: cheaper than by address over a
/// large region, such as SDRAM's 128 MiB). Nothing to do with the cache off (turning it off
/// cleaned it).
pub(crate) fn clean_invalidate_all() {
    if dcache_enabled() {
        dsb();
        all_sets_ways(DCCISW);
        isb();
    }
}

/// Clean and invalidate the whole data cache, then turn it off.
pub(crate) fn disable_dcache() {
    if !dcache_enabled() {
        return;
    }
    // Safety: CCR; then set/way maintenance of the whole (now off) cache.
    unsafe { CCR.write_volatile(ccr() & !CCR_DC) };
    dsb();
    all_sets_ways(DCCISW);
    isb();
}

/// Invalidate the whole data cache, then turn it on.
pub(crate) fn enable_dcache() {
    if dcache_enabled() {
        return;
    }
    all_sets_ways(DCISW);
    // Safety: CCR.
    unsafe { CCR.write_volatile(ccr() | CCR_DC) };
    dsb();
    isb();
}

/// Turn the instruction cache off and invalidate it.
pub(crate) fn disable_icache() {
    // Safety: CCR and ICIALLU.
    unsafe {
        CCR.write_volatile(ccr() & !CCR_IC);
        dsb();
        ICIALLU.write_volatile(0);
    }
    dsb();
    isb();
}

/// Invalidate the instruction cache, then turn it on.
pub(crate) fn enable_icache() {
    if icache_enabled() {
        return;
    }
    // Safety: ICIALLU and CCR.
    unsafe {
        ICIALLU.write_volatile(0);
        dsb();
        isb();
        CCR.write_volatile(ccr() | CCR_IC);
    }
    dsb();
    isb();
}

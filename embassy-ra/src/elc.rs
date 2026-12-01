//! Event Link Controller software events (User's Manual section 19).

use core::sync::atomic::{AtomicBool, Ordering};

use crate::pac;

static STARTED: AtomicBool = AtomicBool::new(false);

// ELCR.ELCON (19.2.1): all event links on.
const ELCR_ELCON: u8 = 1 << 7;
// ELSEGRn (19.2.2): SEG 0, WE 6, WI 7.
const ELSEGR_SEG: u8 = 1 << 0;
const ELSEGR_WE: u8 = 1 << 6;
const ELSEGR_WI: u8 = 1 << 7;
/// MSTPCRC.MSTPC14: the ELC (11.2).
const MSTPC14: u32 = 1 << 14;

/// Generate ELC software event `n` (0–3), the ICU events `ELC_SWEVT0`/`ELC_SWEVT1`
/// (`icu::Event::ELC_SWEVT0`, ...). It can start a DTC transfer or a DMA channel bound to it.
///
/// The ELC and its registers are shared by the cores, so the write sequence (19.2.2: clear WI,
/// set WE, then SEG with WE, then lock with WI) runs under the HAL's cross-core lock.
pub fn software_event(n: u8) {
    assert!(n < 4, "ELC software events are 0-3");
    if !STARTED.load(Ordering::Acquire) {
        // Start the ELC before anyone may skip this: set the flag only once it runs.
        crate::shared::modify_mstp(crate::shared::MstpReg::C, |v| v & !MSTPC14);
        crate::shared::with_register_lock(|| pac::ELC.elcr().modify(|r| r.0 |= ELCR_ELCON));
        STARTED.store(true, Ordering::Release);
    }
    let r = pac::ELC.elsegr(n as usize);
    crate::shared::with_register_lock(|| {
        r.write_value(pac::elc::regs::Elsegr(0));
        r.write_value(pac::elc::regs::Elsegr(ELSEGR_WE));
        r.write_value(pac::elc::regs::Elsegr(ELSEGR_WE | ELSEGR_SEG));
        r.write_value(pac::elc::regs::Elsegr(ELSEGR_WI));
    });
}

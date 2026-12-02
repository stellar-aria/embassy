//! Event Link Controller software events (User's Manual section 19).

use core::sync::atomic::{AtomicBool, Ordering};

use crate::pac;

static STARTED: AtomicBool = AtomicBool::new(false);

/// Generate ELC software event `n` (0–3), the ICU events `ELC_SWEVT0`/`ELC_SWEVT1`
/// (`icu::Event::ELC_SWEVT0`, ...). It can start a DTC transfer or a DMA channel bound to it.
///
/// The ELC and its registers are shared by the cores, so the write sequence (19.2.2: clear WI,
/// set WE, then SEG with WE, then lock with WI) runs under the HAL's cross-core lock.
pub fn software_event(n: u8) {
    assert!(n < 4, "ELC software events are 0-3");
    if !STARTED.load(Ordering::Acquire) {
        // Start the ELC before anyone may skip this: set the flag only once it runs.
        crate::shared::set_module_stop(crate::shared::Module::Elc, false);
        crate::shared::with_register_lock(|| pac::ELC.elcr().modify(|w| w.set_elcon(true)));
        STARTED.store(true, Ordering::Release);
    }
    let r = pac::ELC.elsegr(n as usize);
    crate::shared::with_register_lock(|| {
        // ELCR.ELCON (19.2.1) is on; ELSEGRn (19.2.2): WI 0, then WE, then SEG with WE, then WI.
        r.write(|_| {});
        r.write(|w| w.set_we(true));
        r.write(|w| {
            w.set_we(true);
            w.set_seg(true);
        });
        r.write(|w| w.set_wi(true));
    });
}

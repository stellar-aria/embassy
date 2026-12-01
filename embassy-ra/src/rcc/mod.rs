//! Clocks: the clock tree configuration, its plan, and the RA8M2 bring-up sequence.

// The register sequence (and so the `bits()` encoders) is left out of host tests.
#[cfg_attr(test, allow(dead_code))]
mod plan;
#[cfg(not(test))]
mod ra8m2;

use core::cell::UnsafeCell;

pub use plan::*;

struct ClocksCell(UnsafeCell<Option<Clocks>>);
// Safety: written once by `init` before anything can read it; read-only afterwards.
unsafe impl Sync for ClocksCell {}
static CLOCKS: ClocksCell = ClocksCell(UnsafeCell::new(None));

/// The clock frequencies set by [`crate::init`]. Panics if called before `init`.
pub fn clocks() -> &'static Clocks {
    // Safety: see `ClocksCell`.
    unsafe { (*CLOCKS.0.get()).as_ref() }.expect("embassy_ra::init has not run")
}

/// Plan `config`, apply it to the hardware and record the result.
#[cfg(not(test))]
pub(crate) fn init(config: Config) {
    let clocks = match plan(&config) {
        Ok(c) => c,
        Err(e) => panic!("impossible clock config: {:?}", e),
    };
    ra8m2::apply(&config, &clocks);
    // Safety: init runs once (Peripherals::take guards it), before any reader.
    unsafe { *CLOCKS.0.get() = Some(clocks) };
}

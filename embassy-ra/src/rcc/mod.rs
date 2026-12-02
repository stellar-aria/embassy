//! Clocks: the clock tree configuration, its plan, and the RA8M2 bring-up sequence.

// The register sequence (and so the `bits()` encoders) is left out of host tests.
#[cfg_attr(test, allow(dead_code))]
mod plan;
#[cfg(not(test))]
mod ra8m2;
#[cfg_attr(test, allow(dead_code))]
mod values;

pub use plan::*;

/// The clock frequencies `init_primary` set. Works on both cores (the M33 reads the primary's
/// record in the shared state). Panics before `init_primary` / `init_secondary`.
#[cfg(not(test))]
pub fn clocks() -> &'static Clocks {
    crate::shared::clocks().expect("embassy-ra: clocks() before init")
}

/// Plan `config` and apply it to the hardware; returns the clocks.
#[cfg(not(test))]
pub(crate) fn init(config: Config) -> Clocks {
    let clocks = match plan(&config) {
        Ok(c) => c,
        Err(e) => panic!("impossible clock config: {:?}", e),
    };
    ra8m2::apply(&config, &clocks);
    ra8m2::gpt_sync_clock();
    clocks
}

/// OCTACLK sources (OCTACKCR.OCTACKSEL, 9.2.45).
#[cfg_attr(test, allow(dead_code))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum OctaClkSrc {
    Pll1Q = 0b0111,
}

/// Switch OCTACLK to `src` / OCTACKDIV code `div` (9.2.40). Returns MSTPCRB as it was.
#[cfg(not(test))]
pub(crate) fn set_octaclk(src: OctaClkSrc, div: u8) -> crate::pac::mstp::regs::Mstpcrb {
    ra8m2::set_octaclk(src as u8, div)
}

/// USBCLK sources (USBCKCR.USBCKSEL, 9.2.44).
#[cfg_attr(test, allow(dead_code))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum UsbClkSrc {
    Pll2Q = 0b1001,
}

#[cfg(not(test))]
pub(crate) use values::may_switch_bclka;

/// Plan `config` and apply it again, for the hardware tests of a re-run bring-up (what a program
/// started by another meets). `clocks()` keeps the first record.
#[cfg(all(feature = "_test", not(test)))]
#[doc(hidden)]
pub fn __test_reapply(config: Config) {
    let clocks = plan(&config).expect("embassy-ra: impossible clock config");
    ra8m2::apply(&config, &clocks);
}

/// The SDRAM clock: BCLKA if configured (BCKCR.EBCKASEL = 1), else BCLK (Table 9.2).
#[cfg(not(test))]
pub fn sdclk() -> crate::time::Hertz {
    let c = clocks();
    if c.bclka.0 != 0 { c.bclka } else { c.bclk }
}

/// SDCLK pin output on or off (SDCKOCR.SDCKOEN, 9.2.32; PRCR.PRC0 open around it).
#[cfg(not(test))]
pub(crate) fn set_sdclk(on: bool) {
    let sysc = crate::pac::SYSC;
    crate::shared::with_register_lock(|| {
        sysc.prcr_s().write_value(values::prcr(true));
        sysc.sdckocr().write(|w| w.set_sdckoen(on));
        sysc.prcr_s().write_value(values::prcr(false));
    });
}

/// Switch USBCLK to `src` / USBCKDIV code `div`. Returns MSTPCRB as it was.
#[cfg(not(test))]
pub(crate) fn set_usbclk(src: UsbClkSrc, div: u8) -> crate::pac::mstp::regs::Mstpcrb {
    ra8m2::set_usbclk(src as u8, div)
}

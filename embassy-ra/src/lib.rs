#![cfg_attr(not(test), no_std)]
#![allow(async_fn_in_trait)]
#![doc = include_str!("../README.md")]

//! ## Feature flags
//!
//! A chip feature (`r7ka8m2jf`) must be enabled.

// This must go FIRST so that all the other modules see its macros.
mod fmt;

#[cfg(not(feature = "r7ka8m2jf"))]
compile_error!("embassy-ra: enable a chip feature, e.g. `r7ka8m2jf`");

pub use embassy_hal_internal::{Peri, PeripheralType};
#[cfg(feature = "unstable-pac")]
pub use renesas_ra_metapac as pac;
#[cfg(not(feature = "unstable-pac"))]
#[cfg_attr(test, allow(unused_imports))]
pub(crate) use renesas_ra_metapac as pac;

// Generated from the metapac metadata: `peripherals!` and `foreach_pin!`. Before the modules
// that use its macros.
include!(concat!(env!("OUT_DIR"), "/_generated.rs"));

pub mod gpio;
pub mod interrupt;
pub mod rcc;
pub mod time;
#[cfg(feature = "_time-driver")]
pub mod time_driver;

/// HAL configuration.
#[derive(Clone, Copy, Debug, Default)]
#[non_exhaustive]
pub struct Config {
    pub rcc: rcc::Config,
}

impl Config {
    /// The default configuration with `rcc` replaced.
    pub const fn with_rcc(rcc: rcc::Config) -> Self {
        Self { rcc }
    }
}

/// Initialize the HAL: bring up the clocks, and return the peripheral singletons.
///
/// Panics if called more than once, or if `config.rcc` is impossible (see [`rcc::plan`]).
#[cfg(not(test))]
pub fn init(config: Config) -> Peripherals {
    let p = Peripherals::take();
    rcc::init(config.rcc);
    #[cfg(feature = "_time-driver")]
    critical_section::with(time_driver::init);
    p
}

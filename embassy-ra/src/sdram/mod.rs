//! SDRAM through the SDRAM controller (User's Manual section 15.6), at 0x6800_0000.

mod config;
mod pins;
pub use config::{BusWidth, Config, ConfigError, Geometry, Grade, Timing};
pub use pins::{Pins16, Pins32};

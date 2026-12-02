//! SDRAM through the SDRAM controller (User's Manual section 15.6), at 0x6800_0000.

mod pins;
pub use pins::{Pins16, Pins32};

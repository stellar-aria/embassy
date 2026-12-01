//! The runtime claim: which core owns each peripheral, pin, IEL slot and DMA channel.

/// The claim table, in the shared state.
#[repr(C)]
pub struct ClaimTable {
    _reserved: u32,
}

impl ClaimTable {
    pub(crate) const fn new() -> Self {
        Self { _reserved: 0 }
    }
}

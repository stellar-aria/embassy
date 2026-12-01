//! The runtime claim: which core owns each peripheral, pin, IEL slot and DMA channel.
//!
//! Both cores' `init` hand out every singleton; ownership is decided when a driver takes one.
//! Drivers claim what they use in their constructors (and panic with the [`ClaimError`] if the
//! other core has it, Embassy's convention for misuse) and release it when dropped. The table
//! lives in the shared state, under the HAL's cross-core lock.
//!
//! IEL slots and DMA channels are per core (each core has its own ICU and DMAC, User's Manual
//! 14.2 and 17.2), so both cores can hold `Iel(0)` or `DmaChannel(0)`. Everything else is one
//! resource for the chip.

use crate::cpu::Core;

/// Ports 0–9 and A–D.
pub const PORTS: u8 = 14;
/// DMAC channels.
pub const DMA_CHANNELS: u8 = 8;
/// ICU event numbers (IELSRn.IELS is 10 bits).
pub const EVENTS: u16 = 1024;
pub use crate::PERIPHERAL_COUNT;

/// Something a core can own.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Resource {
    /// A peripheral instance, by its index in the chip metadata (`crate::peripheral_index`).
    Peripheral(u16),
    /// A pin.
    Pin { port: u8, pin: u8 },
    /// One of the current core's NVIC slots, IEL0–IEL95.
    Iel(u8),
    /// One of the current core's DMAC channels, 0–7.
    DmaChannel(u8),
    /// An ICU event (Table 14.5). Its interrupt goes to one core (ICU_COMMON.INTSELR), so a core
    /// that binds it owns it.
    Event(u16),
}

/// A resource the other core (or this core, through another driver) already owns.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ClaimError {
    pub resource: Resource,
    pub owner: Core,
}

const FREE: u8 = 0;

const fn owner_code(c: Core) -> u8 {
    c as u8 + 1
}

/// The claim table, in the shared state. `#[repr(C)]` and plain bytes, so both images agree on
/// it and an all-zero table is "nothing claimed".
#[repr(C)]
pub struct ClaimTable {
    peripherals: [u8; PERIPHERAL_COUNT],
    pins: [u8; PORTS as usize * 16],
    /// DMA channel bitmaps, one per core.
    dma: [u32; 2],
    events: [u8; EVENTS as usize],
    /// IEL slot bitmaps, one per core.
    iel: [[u32; 3]; 2],
}

impl ClaimTable {
    pub(crate) const fn new() -> Self {
        Self {
            peripherals: [FREE; PERIPHERAL_COUNT],
            pins: [FREE; PORTS as usize * 16],
            dma: [0; 2],
            events: [FREE; EVENTS as usize],
            iel: [[0; 3]; 2],
        }
    }

    /// The owner byte of a chip-wide resource; panics on an index that doesn't exist.
    fn slot(&mut self, r: Resource) -> &mut u8 {
        match r {
            Resource::Peripheral(i) => &mut self.peripherals[i as usize],
            Resource::Pin { port, pin } => {
                assert!(port < PORTS && pin < 16, "no such pin");
                &mut self.pins[port as usize * 16 + pin as usize]
            }
            Resource::Event(e) => &mut self.events[e as usize],
            Resource::Iel(_) | Resource::DmaChannel(_) => unreachable!(),
        }
    }

    /// The bitmap word and bit of a per-core resource, or None for a chip-wide one.
    fn per_core(&mut self, r: Resource, core: Core) -> Option<(&mut u32, u32)> {
        match r {
            Resource::Iel(n) => {
                assert!(n < 96, "no such IEL slot");
                Some((&mut self.iel[core as usize][n as usize / 32], 1 << (n % 32)))
            }
            Resource::DmaChannel(c) => {
                assert!(c < DMA_CHANNELS, "no such DMA channel");
                Some((&mut self.dma[core as usize], 1 << c))
            }
            _ => None,
        }
    }

    /// Record `core` as the owner of `r`, or say who owns it.
    pub fn claim(&mut self, r: Resource, core: Core) -> Result<(), ClaimError> {
        if let Some((word, bit)) = self.per_core(r, core) {
            if *word & bit != 0 {
                return Err(ClaimError {
                    resource: r,
                    owner: core,
                });
            }
            *word |= bit;
            return Ok(());
        }
        let s = self.slot(r);
        match *s {
            FREE => {
                *s = owner_code(core);
                Ok(())
            }
            o => Err(ClaimError {
                resource: r,
                owner: Core::from_bits(o - 1),
            }),
        }
    }

    /// Release everything `core` owns (an M33 restarted on its own gives back its last run's
    /// claims when it attaches again).
    pub fn release_all(&mut self, core: Core) {
        let code = owner_code(core);
        for s in self
            .peripherals
            .iter_mut()
            .chain(self.pins.iter_mut())
            .chain(self.events.iter_mut())
        {
            if *s == code {
                *s = FREE;
            }
        }
        self.iel[core as usize] = [0; 3];
        self.dma[core as usize] = 0;
    }

    /// Release `r` if `core` owns it; otherwise do nothing.
    pub fn release(&mut self, r: Resource, core: Core) {
        if let Some((word, bit)) = self.per_core(r, core) {
            *word &= !bit;
            return;
        }
        let s = self.slot(r);
        if *s == owner_code(core) {
            *s = FREE;
        }
    }
}

impl Resource {
    /// Panic on a resource that doesn't exist, before the claim takes the cross-core lock (a panic
    /// while holding it would leave the other core spinning).
    #[cfg_attr(not(target_os = "none"), allow(dead_code))] // only the target's try_claim calls it
    fn validate(self) {
        let ok = match self {
            Resource::Peripheral(i) => (i as usize) < PERIPHERAL_COUNT,
            Resource::Pin { port, pin } => port < PORTS && pin < 16,
            Resource::Iel(n) => n < 96,
            Resource::DmaChannel(c) => c < DMA_CHANNELS,
            Resource::Event(e) => e < EVENTS,
        };
        assert!(ok, "embassy-ra: no such resource {:?}", self);
    }
}

/// Claim `r` for the current core.
#[cfg(not(test))]
pub fn try_claim(r: Resource) -> Result<(), ClaimError> {
    r.validate();
    let core = Core::current();
    crate::shared::with_lock(|s| s.claims.claim(r, core))
}

/// Claim `r` for the current core, panicking if it's taken (for driver constructors).
#[cfg(not(test))]
pub(crate) fn claim_or_panic(r: Resource) {
    if let Err(e) = try_claim(r) {
        panic!("embassy-ra: {:?} is owned by {:?}", e.resource, e.owner);
    }
}

/// Release `r` if the current core owns it.
///
/// # Safety
///
/// No driver of this core may still be using `r`: release only what you claimed yourself with
/// [`try_claim`]. Releasing a resource a live driver holds lets the other core take it from under
/// that driver.
#[cfg(not(test))]
pub unsafe fn release(r: Resource) {
    release_own(r)
}

/// Release a claim the HAL's own driver made, when that driver is done with it.
#[cfg(not(test))]
pub(crate) fn release_own(r: Resource) {
    r.validate();
    let core = Core::current();
    crate::shared::with_lock(|s| s.claims.release(r, core))
}

// Host builds compile the drivers for the plan and claim-table tests, but never run them.
#[cfg(test)]
pub(crate) fn claim_or_panic(_r: Resource) {
    unimplemented!("claims need the target")
}
#[cfg(test)]
pub fn try_claim(_r: Resource) -> Result<(), ClaimError> {
    unimplemented!("claims need the target")
}
#[cfg(test)]
pub(crate) fn release_own(_r: Resource) {
    unimplemented!("claims need the target")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cpu::Core::{Cpu0, Cpu1};

    const P600: Resource = Resource::Pin { port: 6, pin: 0 };

    #[test]
    fn claim_then_other_core_fails() {
        let mut t = ClaimTable::new();
        assert_eq!(t.claim(P600, Cpu0), Ok(()));
        assert_eq!(
            t.claim(P600, Cpu1),
            Err(ClaimError {
                resource: P600,
                owner: Cpu0
            })
        );
    }

    #[test]
    fn release_then_other_core_succeeds() {
        let mut t = ClaimTable::new();
        t.claim(P600, Cpu0).unwrap();
        t.release(P600, Cpu0);
        assert_eq!(t.claim(P600, Cpu1), Ok(()));
    }

    #[test]
    fn release_by_non_owner_is_ignored() {
        let mut t = ClaimTable::new();
        t.claim(P600, Cpu0).unwrap();
        t.release(P600, Cpu1);
        assert_eq!(
            t.claim(P600, Cpu1),
            Err(ClaimError {
                resource: P600,
                owner: Cpu0
            })
        );
    }

    #[test]
    fn iel_slots_are_per_core() {
        let mut t = ClaimTable::new();
        assert_eq!(t.claim(Resource::Iel(0), Cpu0), Ok(()));
        assert_eq!(t.claim(Resource::Iel(0), Cpu1), Ok(()));
        assert_eq!(
            t.claim(Resource::Iel(0), Cpu0),
            Err(ClaimError {
                resource: Resource::Iel(0),
                owner: Cpu0
            })
        );
    }

    #[test]
    fn dma_channels_are_per_core() {
        // Each core has its own DMAC (User's Manual 17.2): channel 3 is a different channel on each.
        let mut t = ClaimTable::new();
        assert_eq!(t.claim(Resource::DmaChannel(3), Cpu0), Ok(()));
        assert_eq!(t.claim(Resource::DmaChannel(3), Cpu1), Ok(()));
        assert_eq!(
            t.claim(Resource::DmaChannel(3), Cpu0),
            Err(ClaimError {
                resource: Resource::DmaChannel(3),
                owner: Cpu0
            })
        );
    }

    #[test]
    fn events_are_chip_wide() {
        let mut t = ClaimTable::new();
        assert_eq!(t.claim(Resource::Event(0x187), Cpu0), Ok(()));
        assert_eq!(
            t.claim(Resource::Event(0x187), Cpu1),
            Err(ClaimError {
                resource: Resource::Event(0x187),
                owner: Cpu0
            })
        );
    }

    #[test]
    fn every_resource_round_trips() {
        let mut all = std::vec::Vec::new();
        all.extend((0..PERIPHERAL_COUNT as u16).map(Resource::Peripheral));
        for port in 0..PORTS {
            all.extend((0..16).map(|pin| Resource::Pin { port, pin }));
        }
        all.extend((0..96).map(Resource::Iel));
        all.extend((0..DMA_CHANNELS).map(Resource::DmaChannel));
        all.extend((0..EVENTS).map(Resource::Event));
        let mut t = ClaimTable::new();
        for r in all {
            assert_eq!(t.claim(r, Cpu0), Ok(()), "{r:?}");
            t.release(r, Cpu0);
            assert_eq!(t.claim(r, Cpu1), Ok(()), "{r:?}");
            if !matches!(r, Resource::Iel(_) | Resource::DmaChannel(_)) {
                assert_eq!(
                    t.claim(r, Cpu0),
                    Err(ClaimError {
                        resource: r,
                        owner: Cpu1
                    }),
                    "{r:?}"
                );
            }
        }
    }

    #[test]
    fn release_all_for_one_core() {
        // An M33 restarted on its own gives back everything its last run held.
        let mut t = ClaimTable::new();
        t.claim(P600, Cpu1).unwrap();
        t.claim(Resource::Iel(4), Cpu1).unwrap();
        t.claim(Resource::DmaChannel(2), Cpu1).unwrap();
        t.claim(Resource::Event(0x18A), Cpu1).unwrap();
        t.claim(Resource::Pin { port: 0, pin: 9 }, Cpu0).unwrap();
        t.claim(Resource::Iel(4), Cpu0).unwrap();
        t.release_all(Cpu1);
        assert_eq!(t.claim(P600, Cpu1), Ok(()));
        assert_eq!(t.claim(Resource::Iel(4), Cpu1), Ok(()));
        assert_eq!(t.claim(Resource::DmaChannel(2), Cpu1), Ok(()));
        assert_eq!(t.claim(Resource::Event(0x18A), Cpu0), Ok(()));
        // CPU0's claims stand.
        assert!(t.claim(Resource::Pin { port: 0, pin: 9 }, Cpu1).is_err());
        assert!(t.claim(Resource::Iel(4), Cpu0).is_err());
    }
}

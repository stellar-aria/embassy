//! Event routing through the ICU: which event each NVIC slot takes, on which core.
//!
//! Each core's NVIC has 96 device interrupt slots, `IEL0`..`IEL95`. A slot takes whichever ICU
//! event its IELSRn selects (RA8M2 User's Manual r01uh1066ej0130, 14.2.17). ICU0 and ICU1 share
//! one address and each serves its own core, so code on the M85 programs the M85's slots.
//!
//! Version 1 allocates slots statically: the time driver takes `IEL0`..`IEL2`. A runtime claim
//! across cores comes in milestone 2.

use crate::pac;
/// An NVIC slot, `IEL0`..`IEL95`.
pub use crate::pac::Interrupt as Iel;

/// An ICU event number (RA8M2 User's Manual, Table 14.5 "Event List").
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Event(pub u16);

impl Event {
    /// GPT320 compare match A (Table 14.5, 0x181).
    pub const GPT0_CCMPA: Event = Event(0x181);
    /// GPT320 compare match B (Table 14.5, 0x182).
    pub const GPT0_CCMPB: Event = Event(0x182);
    /// GPT320 overflow (Table 14.5, 0x187).
    pub const GPT0_OVF: Event = Event(0x187);
    /// GPT321 compare match A (Table 14.5, 0x18A).
    pub const GPT1_CCMPA: Event = Event(0x18A);
    /// GPT321 compare match B (Table 14.5, 0x18B).
    pub const GPT1_CCMPB: Event = Event(0x18B);
    /// GPT321 overflow (Table 14.5, 0x190).
    pub const GPT1_OVF: Event = Event(0x190);
}

/// IELSRn.IR, the slot's interrupt status flag.
const IELSR_IR: u32 = 1 << 16;
const IELSR_IELS: u32 = 0x3FF;

/// Route `event` to NVIC slot `slot` of the current core, claiming the slot. Does not enable the
/// slot in the NVIC. Panics if the slot is already bound on this core.
///
/// Two settings make the route: ICU_COMMON.INTSELRp sends the event's interrupt to CPU0 (bit 0)
/// or CPU1 (bit 1) (User's Manual 14.2.22; a few per-CPU events such as IPC ignore it), and this
/// core's IELSRn selects the event for the slot. INTSELR is shared by the cores, so its bit is
/// changed under the HAL's cross-core lock. Binding an event on one core takes it away from the
/// other.
pub fn bind(slot: Iel, event: Event) {
    crate::claim::claim_or_panic(crate::claim::Resource::Iel(slot as u8));
    let n = event.0 as usize;
    let reg = pac::ICU_COMMON.intselr(n / 32);
    let bit = 1u32 << (n % 32);
    let cpu1 = crate::cpu::Core::current() == crate::cpu::Core::Cpu1;
    crate::shared::with_register_lock(|| {
        reg.modify(|r| {
            if cpu1 {
                r.0 |= bit;
            } else {
                r.0 &= !bit;
            }
        })
    });
    pac::ICU.ielsr(slot as usize).write_value(event.0 as u32 & IELSR_IELS);
}

/// Clear the slot's IR flag, as every handler must before returning (14.5.1). The read-back
/// makes sure the clear has reached the ICU before the handler exits, so the NVIC doesn't
/// re-enter the handler for the same request.
#[inline]
pub fn clear(slot: Iel) {
    let r = pac::ICU.ielsr(slot as usize);
    r.write_value(r.read() & !IELSR_IR);
    let _ = r.read();
}

/// Is the slot's IR flag set?
#[inline]
pub fn is_pending(slot: Iel) -> bool {
    pac::ICU.ielsr(slot as usize).read() & IELSR_IR != 0
}

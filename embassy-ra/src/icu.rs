//! Event routing through the ICU: which event each NVIC slot takes, on which core.
//!
//! Each core's NVIC has 96 device interrupt slots, `IEL0`..`IEL95`. A slot takes whichever ICU
//! event its IELSRn selects (RA8M2 User's Manual r01uh1066ej0130, 14.2.17). ICU0 and ICU1 share
//! one address and each serves its own core, so code on the M85 programs the M85's slots.
//!
//! Binding a slot claims it for the running core, and binding an event claims the event (its
//! interrupt goes to one core). The time driver uses `IEL0`..`IEL2` of its core.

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
    /// ELC software event 0 (Table 14.5, 0x0CC), from `elc::software_event(0)`.
    pub const ELC_SWEVT0: Event = Event(0x0CC);
    /// ELC software event 1 (Table 14.5, 0x0CD), from `elc::software_event(1)`.
    pub const ELC_SWEVT1: Event = Event(0x0CD);
    /// GPT321 compare match A (Table 14.5, 0x18A).
    pub const GPT1_CCMPA: Event = Event(0x18A);
    /// GPT321 compare match B (Table 14.5, 0x18B).
    pub const GPT1_CCMPB: Event = Event(0x18B);
    /// GPT321 overflow (Table 14.5, 0x190).
    pub const GPT1_OVF: Event = Event(0x190);
}

/// IELSRn.DTCE (14.2.17): the slot's event starts the DTC.
const IELSR_DTCE: u32 = 1 << 24;

/// IELSRn.IR, the slot's interrupt status flag.
const IELSR_IR: u32 = 1 << 16;
const IELSR_IELS: u32 = 0x3FF;

/// Route `event` to NVIC slot `slot` of the current core, claiming both the slot and the event.
/// Does not enable the slot in the NVIC. Panics with the [`ClaimError`](crate::claim::ClaimError)
/// if either is taken (see [`try_bind`]).
pub fn bind(slot: Iel, event: Event) {
    if let Err(e) = try_bind(slot, event) {
        panic!("embassy-ra: {:?} is owned by {:?}", e.resource, e.owner);
    }
}

/// Route `event` to NVIC slot `slot` of the current core, or say who holds the event or slot.
///
/// Two settings make the route: ICU_COMMON.INTSELRp sends the event's interrupt to CPU0 (bit 0)
/// or CPU1 (bit 1) (User's Manual 14.2.22; a few per-CPU events such as IPC ignore it), and this
/// core's IELSRn selects the event for the slot. Because the event can only interrupt one core,
/// it is claimed: an event bound on the other core is refused, never rerouted from under it.
/// INTSELR is shared by the cores, so its bit is changed under the HAL's cross-core lock.
pub fn try_bind(slot: Iel, event: Event) -> Result<(), crate::claim::ClaimError> {
    try_bind_with(slot, event, 0)
}

/// [`try_bind`] with extra IELSRn bits (DTCE), set in the same write as the event so no event can
/// arrive between routing it and handing it to the DTC (18.5).
fn try_bind_with(slot: Iel, event: Event, extra: u32) -> Result<(), crate::claim::ClaimError> {
    use crate::claim::{Resource, release_own as release, try_claim};
    let ev = Resource::Event(event.0);
    // IPC events are per CPU (each core's ICU sees its own); the other core binds them too.
    let per_cpu = is_per_cpu(event);
    if !per_cpu {
        try_claim(ev)?;
    }
    if let Err(e) = try_claim(Resource::Iel(slot as u8)) {
        if !per_cpu {
            release(ev);
        }
        return Err(e);
    }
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
    pac::ICU
        .ielsr(slot as usize)
        .write_value((event.0 as u32 & IELSR_IELS) | extra);
    Ok(())
}

/// Like [`bind`], and also route the slot's event to the DTC (IELSRn.DTCE): each event then starts
/// the DTC transfer whose vector entry is the slot number (18.3).
pub fn bind_dtc(slot: Iel, event: Event) {
    if let Err(e) = try_bind_with(slot, event, IELSR_DTCE) {
        panic!("embassy-ra: {:?} is owned by {:?}", e.resource, e.owner);
    }
}

/// Undo [`bind`] / [`bind_dtc`]: the slot takes no event, and the slot and event claims are released.
pub(crate) fn unbind(slot: Iel, event: Event) {
    use crate::claim::{Resource, release_own as release};
    pac::ICU.ielsr(slot as usize).write_value(0);
    release(Resource::Iel(slot as u8));
    if !is_per_cpu(event) {
        release(Resource::Event(event.0));
    }
}

/// Events every core's ICU sees on its own (ICU_COMMON.INTSELR doesn't apply, 14.2.22): DBG CTI,
/// IPC IRQ0/IRQ1, FPU exception.
fn is_per_cpu(event: Event) -> bool {
    matches!(event.0, 88 | 89 | 91 | 92 | 101)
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

//! The two cores, and starting the M33.

use crate::pac;

/// A core of the RA8M2.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Core {
    /// CPU0, the Cortex-M85 (the primary, boot core).
    Cpu0 = 0,
    /// CPU1, the Cortex-M33.
    Cpu1 = 1,
}

impl Core {
    /// The core running this code (CPU_CTRL.CPUIDR.CPUID, User's Manual 2.9.1.11).
    pub fn current() -> Core {
        if pac::CPU_CTRL.cpuidr().read().0 & 1 == 0 {
            Core::Cpu0
        } else {
            Core::Cpu1
        }
    }

    pub(crate) const fn from_bits(b: u8) -> Core {
        if b & 1 == 0 { Core::Cpu0 } else { Core::Cpu1 }
    }

    /// The other core.
    pub const fn other(self) -> Core {
        match self {
            Core::Cpu0 => Core::Cpu1,
            Core::Cpu1 => Core::Cpu0,
        }
    }
}

/// Why `start_secondary` refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum StartError {
    /// The vector table address isn't 128-byte aligned (CPU1INITVTOR ignores bits 6:0).
    Misaligned,
    /// Called on the M33: only the primary core starts the secondary.
    NotPrimary,
    /// The M33 is already running (CPU1ACTCSR.ACT = 1).
    AlreadyRunning,
    /// The M33 didn't report active after the request.
    TimedOut,
    /// `init_primary` hasn't run: there is no shared state for the M33 to attach to.
    NotInitialized,
    /// CPU1WAITCR.CPUWAIT is set, so the M33 would stall out of reset (2.9.1.8).
    CpuWait,
}

// CPUnACTCSR (2.9.1.9): KEY 0xA5 in 15:8, ACTREQ bit 0; ACT bit 7 reads the state.
#[cfg(not(test))]
const ACTCSR_REQUEST: u16 = 0xA501;
#[cfg(not(test))]
const ACTCSR_ACT: u16 = 1 << 7;
#[cfg(not(test))]
const ACT_POLLS: u32 = 1_000_000;

#[cfg(not(test))]
/// Start the M33 from the vector table at `vector_address` (its initial SP and reset vector).
///
/// Call it on the M85 after [`crate::init_primary`], so the shared state is ready when the M33
/// runs [`crate::init_secondary`]. The M33 image must already be in memory; where it lives and
/// who puts it there is up to the application (User's Manual 2.6: the M33 boots Secure from
/// CPU1INITVTOR, and CPU1WAITCR is left 0 so it runs at once).
pub fn start_secondary(vector_address: u32) -> Result<(), StartError> {
    if vector_address & 0x7F != 0 {
        return Err(StartError::Misaligned);
    }
    if Core::current() != Core::Cpu0 {
        return Err(StartError::NotPrimary);
    }
    let ctrl = pac::CPU_CTRL;
    if ctrl.actcsr(1).read().0 & ACTCSR_ACT != 0 {
        return Err(StartError::AlreadyRunning);
    }
    if !crate::shared::primary_initialized() {
        return Err(StartError::NotInitialized);
    }
    if ctrl.waitcr(1).read().0 & 1 != 0 {
        return Err(StartError::CpuWait);
    }
    crate::shared::with_lock(|s| s.arm_start());
    // Everything the M33 will read (its image, the shared state) must be in SRAM first.
    crate::shared::flush();
    cortex_m::asm::dsb();
    ctrl.initvtor(1)
        .write_value(pac::cpu_ctrl::regs::Cpuinitvtor(vector_address));
    ctrl.actcsr(1)
        .write_value(pac::cpu_ctrl::regs::Cpuactcsr(ACTCSR_REQUEST));
    if (0..ACT_POLLS).any(|_| ctrl.actcsr(1).read().0 & ACTCSR_ACT != 0) {
        Ok(())
    } else {
        Err(StartError::TimedOut)
    }
}

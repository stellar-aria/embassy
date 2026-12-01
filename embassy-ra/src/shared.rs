//! HAL state shared by the two cores.
//!
//! One `SharedState` lives in the `.shared_hal` section, which the linker fragment
//! `embassy-ra-shared.x` places in the `SHARED` memory region. Both images must define `SHARED`
//! at the same address. `init_primary` writes it before the M33 starts; `init_secondary` checks
//! it and reads the clocks from it.
//!
//! Mutual exclusion between the cores is IPC hardware semaphore 0 (`with_lock`), which the HAL
//! reserves.

use crate::claim::ClaimTable;
use crate::rcc::Clocks;

/// "RAHL": the primary has initialized the shared state.
pub(crate) const MAGIC: u32 = 0x5241_484C;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SharedError {
    /// No primary has initialized the shared state.
    NoPrimary,
    /// The shared state was written by an image built from a different HAL or chip layout.
    LayoutMismatch,
}

/// The state shared by the cores. `align(32)`: it occupies whole cache lines, so the M85 can clean
/// and invalidate it alone when its D-cache is on.
#[repr(C, align(32))]
pub struct SharedState {
    pub(crate) magic: u32,
    pub(crate) layout_hash: u32,
    pub(crate) clocks: Clocks,
    pub(crate) claims: ClaimTable,
}

impl SharedState {
    pub(crate) const fn new(clocks: Clocks, layout_hash: u32) -> Self {
        Self {
            magic: MAGIC,
            layout_hash,
            clocks,
            claims: ClaimTable::new(),
        }
    }

    /// Is this a state a primary built from the same layout wrote?
    pub fn check(&self, expected_hash: u32) -> Result<(), SharedError> {
        if self.magic != MAGIC {
            return Err(SharedError::NoPrimary);
        }
        if self.layout_hash != expected_hash {
            return Err(SharedError::LayoutMismatch);
        }
        Ok(())
    }
}

#[cfg(not(test))]
mod runtime {
    use core::cell::UnsafeCell;
    use core::mem::MaybeUninit;

    use super::*;
    use crate::pac;

    struct Cell(UnsafeCell<MaybeUninit<SharedState>>);
    // Safety: accessed through `state`/`state_mut`, under `with_lock` once both cores run.
    unsafe impl Sync for Cell {}

    #[unsafe(link_section = ".shared_hal")]
    static SHARED: Cell = Cell(UnsafeCell::new(MaybeUninit::uninit()));

    fn ptr() -> *mut SharedState {
        SHARED.0.get().cast()
    }

    /// Cache maintenance for the shared state on the M85 (the M33 has no D-cache here): the other
    /// core reads and writes SRAM, not our cache lines.
    fn dcache_op(clean: bool, invalidate: bool) {
        if !cortex_m::peripheral::SCB::dcache_enabled() {
            return;
        }
        let mut cp = unsafe { cortex_m::Peripherals::steal() };
        let addr = ptr() as usize;
        let size = core::mem::size_of::<SharedState>();
        // Safety: the range is exactly the shared state, whole cache lines (align(32)).
        unsafe {
            match (clean, invalidate) {
                (true, true) => cp.SCB.clean_invalidate_dcache_by_address(addr, size),
                (true, false) => cp.SCB.clean_dcache_by_address(addr, size),
                (false, true) => cp.SCB.invalidate_dcache_by_address(addr, size),
                (false, false) => {}
            }
        }
    }

    /// Write the shared state out to SRAM for the other core.
    pub(crate) fn flush() {
        dcache_op(true, false);
    }

    /// (Re)initialize the shared state, unconditionally: whatever a previous run left in SRAM is
    /// not trusted. Primary only, before the secondary starts.
    pub(crate) fn init_primary(clocks: Clocks) {
        // Safety: the secondary isn't running yet, so nothing else touches the state.
        unsafe { ptr().write(SharedState::new(clocks, crate::LAYOUT_HASH)) };
        flush();
    }

    // CACHE.SCACTL (User's Manual 2.16.3.12): ENS, the M33's S-Cache enable. The S-Cache covers
    // 0x2000_0000-0xDFFF_FFFF, SHARED included, and is whole-cache maintained only.
    const SCACTL: usize = 0x40;
    const SCACTL_ENS: u32 = 1 << 0;

    /// The shared state is read and written uncached on the M33: with its S-Cache on, the M33
    /// would see a stale claim table. Refuse rather than share through it. Checked before the
    /// semaphore is taken, so the panic doesn't leave the lock held.
    fn assert_m33_uncached() {
        if crate::cpu::Core::current() == crate::cpu::Core::Cpu1 {
            // Safety: SCACTL is a 32-bit register of the CACHE block.
            let scactl = unsafe { ((pac::CACHE.as_ptr() as usize + SCACTL) as *const u32).read_volatile() };
            assert!(
                scactl & SCACTL_ENS == 0,
                "embassy-ra: the M33 S-Cache must stay off (it caches the shared state)"
            );
        }
    }

    /// Check the state a primary left, for `init_secondary`.
    pub(crate) fn attach() -> Result<(), SharedError> {
        assert_m33_uncached();
        dcache_op(false, true);
        // Safety: read-only; any bit pattern is a valid SharedState (plain integers).
        unsafe { (*ptr()).check(crate::LAYOUT_HASH) }
    }

    /// The shared state, for reads of what doesn't change after init (the clocks).
    pub(crate) fn state() -> &'static SharedState {
        // Safety: written by init_primary before any reader on either core.
        unsafe { &*ptr() }
    }

    // IPCSEMn (User's Manual 3.2.3): a word read returns LOCK and sets it; writing 1 to LOCK
    // clears it.
    const HAL_SEMAPHORE: usize = 0;

    /// Run `f` with the shared state, holding the local critical section and IPC semaphore 0, so
    /// neither the other core nor an interrupt on this one is in a `with_lock` at the same time.
    /// Every HAL read-modify-write of a register both cores can write goes through here too.
    pub(crate) fn with_lock<R>(f: impl FnOnce(&mut SharedState) -> R) -> R {
        assert_m33_uncached();
        with_semaphore(|| {
            dcache_op(false, true);
            // Safety: we hold the semaphore and this core's critical section.
            let r = f(unsafe { &mut *ptr() });
            dcache_op(true, false);
            r
        })
    }

    /// Run `f` holding this core's critical section and IPC semaphore 0.
    pub(crate) fn with_semaphore<R>(f: impl FnOnce() -> R) -> R {
        critical_section::with(|_| {
            let sem = pac::IPC.ipcsem(HAL_SEMAPHORE);
            while sem.read().0 & 1 != 0 {
                core::hint::spin_loop();
            }
            // Acquire: nothing protected may be accessed (by the compiler or the core) before the
            // semaphore read that took the lock. The asm barrier is also a compiler fence.
            cortex_m::asm::dmb();
            let r = f();
            cortex_m::asm::dsb();
            sem.write_value(pac::ipc::regs::Ipcsem(1));
            r
        })
    }
}

#[cfg(not(test))]
pub(crate) use runtime::*;

/// Run `f` holding the HAL's cross-core lock, for a read-modify-write of a register both cores
/// write (PFS and PWPR, a port's PCNTR1, MSTPCRx). On the host (tests) it just runs `f`.
pub(crate) fn with_register_lock<R>(f: impl FnOnce() -> R) -> R {
    #[cfg(not(test))]
    {
        // Registers need no cache maintenance (device memory), so this takes only the semaphore
        // and the critical section, not with_lock's clean/invalidate of the shared state.
        runtime::with_semaphore(f)
    }
    #[cfg(test)]
    {
        f()
    }
}

/// The module stop control registers (MSTPCRA–E).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MstpReg {
    A,
    B,
    C,
    D,
    E,
}

/// Read-modify-write a module stop register. Both cores write these, so every HAL write goes
/// through here.
pub fn modify_mstp(reg: MstpReg, f: impl FnOnce(u32) -> u32) {
    let mstp = crate::pac::MSTP;
    let r = match reg {
        MstpReg::A => mstp.mstpcra().as_ptr() as *mut u32,
        MstpReg::B => mstp.mstpcrb().as_ptr() as *mut u32,
        MstpReg::C => mstp.mstpcrc().as_ptr() as *mut u32,
        MstpReg::D => mstp.mstpcrd().as_ptr() as *mut u32,
        MstpReg::E => mstp.mstpcre().as_ptr() as *mut u32,
    };
    // Safety: a 32-bit MSTP register, read and written under the cross-core lock.
    with_register_lock(|| unsafe { r.write_volatile(f(r.read_volatile())) });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rcc::{Config, plan};

    const HASH: u32 = 0x1234_5678;

    fn clocks() -> crate::rcc::Clocks {
        plan(&Config::default()).unwrap()
    }

    #[test]
    fn fresh_state_checks_ok() {
        assert_eq!(SharedState::new(clocks(), HASH).check(HASH), Ok(()));
    }

    #[test]
    fn zeroed_state_is_no_primary() {
        // Safety: SharedState is plain old data; all-zero is what fresh SRAM or a cleared section holds.
        let s: SharedState = unsafe { core::mem::zeroed() };
        assert_eq!(s.check(HASH), Err(SharedError::NoPrimary));
    }

    #[test]
    fn other_hash_is_layout_mismatch() {
        assert_eq!(
            SharedState::new(clocks(), HASH).check(HASH ^ 1),
            Err(SharedError::LayoutMismatch)
        );
    }
}

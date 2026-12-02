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
pub(crate) const MAGIC: u32 = 0x5241_484C; // raw-reg: a marker in RAM, not a register
/// "STRT": `start_secondary` has started the M33 and its `init_secondary` hasn't attached yet.
const START: u32 = 0x5354_5254; // raw-reg: a marker in RAM, not a register

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SharedError {
    /// No primary has initialized the shared state.
    NoPrimary,
    /// The shared state was written by an image built from a different HAL or chip layout.
    LayoutMismatch,
    /// The M33 wasn't started by this boot's `start_secondary` (or has already attached once).
    NotStarted,
}

/// The state shared by the cores. `align(32)`: it occupies whole cache lines, so the M85 can clean
/// and invalidate it alone when its D-cache is on.
#[repr(C, align(32))]
pub struct SharedState {
    pub(crate) magic: u32,
    pub(crate) layout_hash: u32,
    /// `START` from `start_secondary` until `init_secondary` takes it.
    pub(crate) start: u32,
    pub(crate) clocks: Clocks,
    pub(crate) claims: ClaimTable,
}

impl SharedState {
    pub(crate) const fn new(clocks: Clocks, layout_hash: u32) -> Self {
        Self {
            magic: MAGIC,
            layout_hash,
            start: 0,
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

    /// Mark the M33 as started by `start_secondary` (primary, before activating it).
    pub(crate) fn arm_start(&mut self) {
        self.start = START;
    }

    /// For `init_secondary`: check the state, and take this boot's start (once).
    pub(crate) fn take_start(&mut self, expected_hash: u32) -> Result<(), SharedError> {
        self.check(expected_hash)?;
        if self.start != START {
            return Err(SharedError::NotStarted);
        }
        self.start = 0;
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
        if !crate::cache::dcache_enabled() {
            return;
        }
        let addr = ptr() as usize;
        let size = core::mem::size_of::<SharedState>();
        match (clean, invalidate) {
            (true, true) => crate::cache::clean_invalidate(addr, size),
            (true, false) => crate::cache::clean(addr, size),
            // Safety: the range is exactly the shared state, whole cache lines (align(32)).
            (false, true) => unsafe { crate::cache::invalidate(addr, size) },
            (false, false) => {}
        }
    }

    /// Write the shared state out to SRAM for the other core.
    pub(crate) fn flush() {
        dcache_op(true, false);
    }

    unsafe extern "C" {
        /// Defined only by the `embassy-ra-shared.x` linker fragment: an image linked without it
        /// fails to link instead of placing the shared state wherever the linker likes.
        static __embassy_ra_shared: u8;
    }

    fn assert_placed() {
        // Safety: only the symbol's address is used.
        // black_box: LLVM assumes distinct symbols have distinct addresses and would fold the
        // comparison to false.
        let placed = core::hint::black_box(core::ptr::addr_of!(__embassy_ra_shared) as usize);
        assert!(
            placed == core::hint::black_box(ptr() as usize),
            "embassy-ra: .shared_hal is at {:#x}, not where embassy-ra-shared.x put it ({:#x})",
            ptr() as usize,
            placed
        );
    }

    /// This image's copy of the clocks: written once by `init_primary` / `attach`, read by
    /// `rcc::clocks()` without touching the shared state.
    struct ClocksCell(UnsafeCell<MaybeUninit<Clocks>>);
    // Safety: written once before any reader (init), read-only afterwards.
    unsafe impl Sync for ClocksCell {}
    static CLOCKS: ClocksCell = ClocksCell(UnsafeCell::new(MaybeUninit::uninit()));
    static CLOCKS_SET: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

    fn set_clocks(c: Clocks) {
        // Safety: once, during init, before any reader.
        unsafe { (*CLOCKS.0.get()).write(c) };
        CLOCKS_SET.store(true, core::sync::atomic::Ordering::Release);
    }

    /// The clocks recorded at init; `None` before `init_primary` / `init_secondary`.
    pub(crate) fn clocks() -> Option<&'static Clocks> {
        if CLOCKS_SET.load(core::sync::atomic::Ordering::Acquire) {
            // Safety: written once before CLOCKS_SET.
            Some(unsafe { (*CLOCKS.0.get()).assume_init_ref() })
        } else {
            None
        }
    }

    /// (Re)initialize the shared state, unconditionally: whatever a previous run left in SRAM is
    /// not trusted. Primary only, before the secondary starts.
    pub(crate) fn init_primary(clocks: Clocks) {
        assert_placed();
        // Safety: the secondary isn't running yet, so nothing else touches the state.
        unsafe { ptr().write(SharedState::new(clocks, crate::LAYOUT_HASH)) };
        // The semaphore is the HAL's alone and nothing holds it before the M33 runs: release it in
        // case a previous run stopped while holding it.
        pac::IPC.ipcsem(HAL_SEMAPHORE).write(|w| w.set_lock(true));
        set_clocks(clocks);
        flush();
        PRIMARY_DONE.store(true, core::sync::atomic::Ordering::Release);
    }

    /// Set by this image's `init_primary`. In `.bss`, so zero at every boot: SRAM keeps a valid
    /// looking shared state across resets, which says nothing about this boot.
    static PRIMARY_DONE: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

    /// Whether this boot's `init_primary` has run on this core (for `start_secondary`).
    pub(crate) fn primary_initialized() -> bool {
        PRIMARY_DONE.load(core::sync::atomic::Ordering::Acquire)
    }

    /// Whether SRAM holds a state written by an image of this layout (for `attach`).
    pub(crate) fn initialized() -> bool {
        // Safety: plain integer reads of the state's first words (any bit pattern is valid).
        let (magic, hash) = unsafe {
            (
                core::ptr::addr_of!((*ptr()).magic).read_volatile(), // raw-reg: shared state in RAM
                core::ptr::addr_of!((*ptr()).layout_hash).read_volatile(), // raw-reg: shared state in RAM
            )
        };
        magic == MAGIC && hash == crate::LAYOUT_HASH
    }

    // CACHE.SCACTL.ENS (User's Manual 2.16.3.12) is the M33's S-Cache enable. The S-Cache covers
    // 0x2000_0000-0xDFFF_FFFF, SHARED included, and is whole-cache maintained only.

    /// The shared state is read and written uncached on the M33: with its S-Cache on, the M33
    /// would see a stale claim table. Refuse rather than share through it. Checked before the
    /// semaphore is taken, so the panic doesn't leave the lock held.
    fn assert_m33_uncached() {
        if crate::cpu::Core::current() == crate::cpu::Core::Cpu1 {
            assert!(
                !pac::CACHE.scactl().read().ens(),
                "embassy-ra: the M33 S-Cache must stay off (it caches the shared state)"
            );
        }
    }

    /// For `init_secondary`: check the state a primary left, take this boot's start, give back
    /// whatever a previous run of this core still held (an M33 restarted on its own), and copy the
    /// clocks.
    pub(crate) fn attach() -> Result<(), SharedError> {
        assert_m33_uncached();
        assert_placed();
        if !initialized() {
            // Not even a valid state: don't take the lock a garbage state may not have set up.
            let magic = unsafe { core::ptr::addr_of!((*ptr()).magic).read_volatile() }; // raw-reg: shared state in RAM
            return Err(if magic == MAGIC {
                SharedError::LayoutMismatch
            } else {
                SharedError::NoPrimary
            });
        }
        let core = crate::cpu::Core::current();
        let clocks = with_lock(|s| {
            s.take_start(crate::LAYOUT_HASH)?;
            s.claims.release_all(core);
            Ok(s.clocks)
        })?;
        set_clocks(clocks);
        Ok(())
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

    /// Whether this core holds the semaphore (set and checked inside its critical section).
    static HELD: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

    /// Run `f` holding this core's critical section and IPC semaphore 0.
    ///
    /// The critical section is taken per attempt: while the other core holds the semaphore, this
    /// core spins with interrupts enabled, so its interrupt latency doesn't include the other
    /// core's hold time. `f` must not take the lock again (that panics rather than deadlocking).
    pub(crate) fn with_semaphore<R>(f: impl FnOnce() -> R) -> R {
        let sem = pac::IPC.ipcsem(HAL_SEMAPHORE);
        let mut f = Some(f);
        loop {
            let done = critical_section::with(|_| {
                if HELD.load(core::sync::atomic::Ordering::Relaxed) {
                    panic!("embassy-ra: nested use of the cross-core lock");
                }
                if sem.read().lock() {
                    return None;
                }
                // Acquire: nothing protected may be accessed (by the compiler or the core) before
                // the semaphore read that took the lock. The asm barrier is also a compiler fence.
                cortex_m::asm::dmb();
                HELD.store(true, core::sync::atomic::Ordering::Relaxed);
                let r = (f.take().unwrap())();
                HELD.store(false, core::sync::atomic::Ordering::Relaxed);
                cortex_m::asm::dsb();
                sem.write(|w| w.set_lock(true));
                Some(r)
            });
            if let Some(r) = done {
                return r;
            }
            core::hint::spin_loop();
        }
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

mod sealed_mstp {
    pub trait Sealed {}
}

/// A module stop control register's value type (MSTPCRA–E).
pub trait MstpRegister: sealed_mstp::Sealed + Copy {}

macro_rules! mstp_register {
    ($($t:ident),*) => {$(
        impl sealed_mstp::Sealed for crate::pac::mstp::regs::$t {}
        impl MstpRegister for crate::pac::mstp::regs::$t {}
    )*};
}
mstp_register!(Mstpcra, Mstpcrb, Mstpcrc, Mstpcrd, Mstpcre);

/// Read-modify-write a module stop register (`pac::MSTP.mstpcrb()`, ...) through its fields,
/// under the cross-core lock: both cores write these, so every HAL write goes through here. Takes
/// only the MSTPCRx registers.
pub fn modify_mstp<T: MstpRegister>(reg: crate::pac::common::Reg<T, crate::pac::common::RW>, f: impl FnOnce(&mut T)) {
    with_register_lock(|| reg.modify(f));
}

/// A module the HAL stops and starts (its MSTPCRx bit, ch17 / User's Manual 11.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Module {
    /// DMAC0 and DTC0 (MSTPA22), DMAC1 and DTC1 (MSTPA23): one pair per core.
    Dmac0,
    Dmac1,
    Iic0,
    Iic1,
    Iic2,
    Usbfs,
    Usbhs,
    /// OSPI0 and DOTF0; OSPI1 and DOTF1.
    Ospi0,
    Ospi1,
    Spi0,
    Spi1,
    Elc,
    Ssie0,
    Adc,
    Tsn,
    Gpt320,
    Gpt321,
    Gpt322,
}

impl Module {
    /// The DMAC/DTC pair core `core` uses.
    pub fn dmac(core: crate::cpu::Core) -> Self {
        match core {
            crate::cpu::Core::Cpu0 => Module::Dmac0,
            crate::cpu::Core::Cpu1 => Module::Dmac1,
        }
    }
}

macro_rules! modules {
    ($($m:ident: $reg:ident.$get:ident / $set:ident;)*) => {
        /// Stop (`true`) or start `m`, and wait until MSTPCRx reads back the new state (a
        /// started module may be accessed once it does, ch17 note).
        pub fn set_module_stop(m: Module, stop: bool) {
            with_register_lock(|| set_module_stop_locked(m, stop));
        }

        /// [`set_module_stop`] for a caller already holding the cross-core register lock.
        pub(crate) fn set_module_stop_locked(m: Module, stop: bool) {
            match m {
                $(Module::$m => crate::pac::MSTP.$reg().modify(|w| w.$set(stop)),)*
            }
            let mut n = 0u32;
            while module_stopped(m) != stop {
                n += 1;
                assert!(n < 1_000_000, "embassy-ra: module stop of {:?} didn't take", m);
            }
        }

        /// Whether `m` is module-stopped.
        pub fn module_stopped(m: Module) -> bool {
            match m {
                $(Module::$m => crate::pac::MSTP.$reg().read().$get(),)*
            }
        }
    };
}

modules! {
    Dmac0: mstpcra.mstpa22 / set_mstpa22;
    Dmac1: mstpcra.mstpa23 / set_mstpa23;
    Iic0: mstpcrb.mstpb9 / set_mstpb9;
    Iic1: mstpcrb.mstpb8 / set_mstpb8;
    Iic2: mstpcrb.mstpb7 / set_mstpb7;
    Usbfs: mstpcrb.mstpb11 / set_mstpb11;
    Usbhs: mstpcrb.mstpb12 / set_mstpb12;
    Ospi0: mstpcrb.mstpb16 / set_mstpb16;
    Ospi1: mstpcrb.mstpb17 / set_mstpb17;
    Spi0: mstpcrb.mstpb19 / set_mstpb19;
    Spi1: mstpcrb.mstpb18 / set_mstpb18;
    Elc: mstpcrc.mstpc14 / set_mstpc14;
    Ssie0: mstpcrc.mstpc8 / set_mstpc8;
    Adc: mstpcrd.mstpd21 / set_mstpd21;
    Tsn: mstpcrd.mstpd22 / set_mstpd22;
    Gpt320: mstpcre.mstpe31 / set_mstpe31;
    Gpt321: mstpcre.mstpe30 / set_mstpe30;
    Gpt322: mstpcre.mstpe29 / set_mstpe29;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rcc::{Config, plan};

    const HASH: u32 = 0x1234_5678; // raw-reg: a test value, not a register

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

    #[test]
    fn secondary_needs_a_fresh_start() {
        // init_secondary attaches once per start_secondary: SRAM keeps a valid state across
        // resets, and an M33 started some other way must not attach to an old one.
        let mut s = SharedState::new(clocks(), HASH);
        assert_eq!(s.take_start(HASH), Err(SharedError::NotStarted));
        s.arm_start();
        assert_eq!(s.take_start(HASH), Ok(()));
        assert_eq!(s.take_start(HASH), Err(SharedError::NotStarted));
    }
}

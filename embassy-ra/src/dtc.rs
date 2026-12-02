//! The Data Transfer Controller (User's Manual section 18): transfers started by interrupt events.
//!
//! Each core has its own DTC (DTC0 for CPU0, DTC1 for CPU1, at the same address). A transfer is
//! attached to an NVIC slot: the DTC's vector number is the slot number (18.3), so the slot's
//! event (with IELSRn.DTCE set) starts the transfer described by that slot's vector entry. After
//! the last data transfer the DTC raises the slot's CPU interrupt (MRB.DISEL = 0), which completes
//! [`Dtc::run`].
//!
//! The vector table is a static of this image, so each core has its own.

use core::future::poll_fn;
use core::marker::PhantomData;
use core::pin::Pin;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use core::task::Poll;

use embassy_hal_internal::Peri;
use embassy_hal_internal::drop::OnDrop;
use embassy_sync::waitqueue::AtomicWaker;

use crate::cpu::Core;
use crate::dma::{Word, dcache_clean, dcache_invalidate_after};
use crate::icu::{self, Event};
use crate::interrupt::typelevel::{Binding, Handler, Interrupt};
use crate::pac;

/// One transfer, as the DTC reads it from memory (18.3.1): byte 1 MRC, byte 2 MRB, byte 3 MRA, then
/// SAR, DAR, CRB (offset 0x0C) and CRA (0x0E), 16-byte aligned.
#[derive(Clone, Copy)]
#[repr(C, align(16))]
struct Info {
    _reserved: u8,
    mrc: u8,
    mrb: u8,
    mra: u8,
    sar: u32,
    dar: u32,
    crb: u16,
    cra: u16,
}

// MRA (18.2.2): MD 7:6 (00 normal), SZ 5:4, SM 3:2 (00 fixed, 10 incremented).
// MRB (18.2.3): DM 3:2 (00 fixed, 10 incremented); DISEL 5 = 0 (interrupt after the last transfer).
const ADDR_INC: u8 = 0b10;

/// A transfer for [`Dtc::run`]: the 16 bytes the DTC uses and writes back (MRA.WBDIS = 0: SAR, DAR
/// and CRA advance), and a pristine copy `run` restores them from, so a `TransferInfo` can be run
/// again. 32 bytes, one whole cache line, so invalidating it after a transfer touches nothing else.
#[repr(C, align(32))]
pub struct TransferInfo {
    live: Info,
    pristine: Info,
}

impl TransferInfo {
    /// A normal-mode transfer of `count` (1–65 535) units of `W` from `src` to `dst`, one unit per
    /// event, each address incremented or fixed.
    pub fn normal<W: Word>(src: *const W, dst: *mut W, count: u16, src_inc: bool, dst_inc: bool) -> Self {
        assert!(count != 0, "DTC count 0 means 65 536 transfers; use 1..=65 535");
        let sm = if src_inc { ADDR_INC } else { 0 };
        let dm = if dst_inc { ADDR_INC } else { 0 };
        let info = Info {
            _reserved: 0,
            mrc: 0,
            mrb: dm << 2,
            mra: (W::SIZE << 4) | (sm << 2),
            sar: crate::dma::bus_addr(src as usize),
            dar: crate::dma::bus_addr(dst as usize),
            crb: 0,
            cra: count,
        };
        Self {
            live: info,
            pristine: info,
        }
    }
}

/// The DTC vector table (18.3.1): one transfer information address per slot. 1 KB aligned, as
/// DTCVBR_SEC needs.
#[repr(C, align(1024))]
struct Vectors([AtomicU32; 96]);

static VECTORS: Vectors = Vectors([const { AtomicU32::new(0) }; 96]);
static WAKERS: [AtomicWaker; 96] = [const { AtomicWaker::new() }; 96];
static DONE: [AtomicBool; 96] = [const { AtomicBool::new(false) }; 96];

/// Polls waiting for a detached slot's in-flight DTC unit to finish.
const DTC_IDLE_POLLS: u32 = 1_000_000;

// DTCST (18.2.13): DTCST bit 0 starts the module.
const DTCST_START: u8 = 1;

/// Handler for a slot whose event drives a DTC transfer: the CPU interrupt after the last transfer.
pub struct InterruptHandler;

impl<T: Interrupt> Handler<T> for InterruptHandler {
    unsafe fn on_interrupt() {
        let slot = T::IRQ as usize;
        icu::clear(T::IRQ);
        DONE[slot].store(true, Ordering::Release);
        WAKERS[slot].wake();
    }
}

/// This core's DTC.
pub struct Dtc<'d> {
    _p: PhantomData<&'d ()>,
}

impl<'d> Dtc<'d> {
    /// Start this core's DTC with this image's vector table.
    pub fn new(_p: Peri<'d, crate::peripherals::DTC0>) -> Self {
        // MSTPCRA.MSTPA22 (DMAC0, DTC0) or MSTPA23 (DMAC1, DTC1), 11.2.
        let mstp = 1 << (22 + Core::current() as u32);
        crate::shared::modify_mstp(crate::shared::MstpReg::A, |v| v & !mstp);
        let dtc = pac::DTC0;
        dtc.dtcst().write_value(pac::dtc::regs::Dtcst(0));
        dtc.dtcvbr_sec().write_value(VECTORS.0.as_ptr() as u32);
        dtc.dtcst().write_value(pac::dtc::regs::Dtcst(DTCST_START));
        Self { _p: PhantomData }
    }

    /// Attach `info` to `I`'s slot, route `event` to it, and wait until the DTC has done the last
    /// transfer. Dropping the future early detaches the transfer.
    ///
    /// # Safety
    ///
    /// `info`'s source and destination must stay valid for the whole transfer. With the M85
    /// D-cache on, the caller cleans the source and invalidates the destination.
    pub async unsafe fn run<I: Interrupt>(
        &self,
        _irq: impl Binding<I, InterruptHandler>,
        event: Event,
        info: Pin<&mut TransferInfo>,
    ) {
        let slot = I::IRQ;
        let n = slot as usize;
        // Safety: info is pinned and borrowed for the whole run; only its live copy is rewritten.
        let info = unsafe { info.get_unchecked_mut() };
        unsafe { core::ptr::write_volatile(&mut info.live, info.pristine) }; // raw-reg: transfer information in RAM, not a register
        let info_ptr = info as *const TransferInfo;
        DONE[n].store(false, Ordering::Relaxed);
        VECTORS.0[n].store(crate::dma::bus_addr(info_ptr as usize), Ordering::Relaxed);
        dcache_clean(&VECTORS.0[n] as *const _ as usize, 4);
        dcache_clean(info_ptr as usize, core::mem::size_of::<TransferInfo>());
        cortex_m::asm::dsb();

        let detach = || {
            cortex_m::peripheral::NVIC::mask(slot);
            // Stop new activations, then let a unit already in progress for this slot finish
            // (DTCSTS: ACT 15, VECN 7:0, 18.2.14) before `info`'s borrow ends.
            pac::ICU.ielsr(n).write(|_| {});
            let busy = || {
                let s = pac::DTC0.dtcsts().read().0;
                s & (1 << 15) != 0 && (s & 0xFF) as usize == n
            };
            if (0..DTC_IDLE_POLLS).all(|_| busy()) {
                panic!("embassy-ra: DTC transfer on slot {} did not finish", n);
            }
            icu::unbind(slot, event);
            icu::clear(slot);
            cortex_m::peripheral::NVIC::unpend(slot);
            VECTORS.0[n].store(0, Ordering::Relaxed);
        };
        let guard = OnDrop::new(detach);
        // A stale IR or pend from the slot's last use is cleared before the event is routed.
        icu::clear(slot);
        cortex_m::peripheral::NVIC::unpend(slot);
        icu::bind_dtc(slot, event);
        // Safety: InterruptHandler is bound to this slot.
        unsafe { cortex_m::peripheral::NVIC::unmask(slot) };

        poll_fn(|cx| {
            WAKERS[n].register(cx.waker());
            if DONE[n].load(Ordering::Acquire) {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
        guard.defuse();
        detach();
        // The DTC wrote the transfer information back (MRA.WBDIS = 0).
        dcache_invalidate_after(info_ptr as usize, core::mem::size_of::<TransferInfo>());
    }
}

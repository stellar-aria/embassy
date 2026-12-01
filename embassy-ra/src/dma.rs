//! DMA on this core's DMAC (User's Manual section 17).
//!
//! Each core has its own DMAC with eight channels at the same addresses ("DMAC0 is dedicated to
//! CPU0 and can only be accessed from CPU0", 17.2); the singletons `DMAC00`..`DMAC07` are this
//! core's channels 0–7 on either core. A [`Dma`] drives one channel; its completion interrupt
//! (`DMACcn_INT`, Table 14.5: 0x040 + 8 × core + channel) is bound to a slot with
//! `bind_interrupts!`.
//!
//! Transfers are normal-mode (17.3.1.1): one unit per software request or per trigger event. A
//! transfer future that is dropped early stops its channel before the buffers' borrows end.
//!
//! With the M85 D-cache on, the source is cleaned before a transfer and the destination
//! invalidated (cache lines it only partly covers are cleaned and invalidated first, so bytes
//! sharing those lines survive). Don't write bytes that share a cache line with a DMA destination
//! while the transfer runs.

use core::future::poll_fn;
use core::marker::PhantomData;
use core::ops::Range;
use core::sync::atomic::{AtomicU8, Ordering};
use core::task::Poll;

use embassy_hal_internal::drop::OnDrop;
use embassy_hal_internal::{Peri, PeripheralType};
use embassy_sync::waitqueue::AtomicWaker;

use crate::cpu::Core;
use crate::icu::{self, Event};
use crate::interrupt::typelevel::{Binding, Handler, Interrupt};
use crate::pac;

/// DMCRA's transfer count is 16 bits in normal mode (17.2.8): longer copies go in chunks.
pub(crate) const MAX_COUNT: usize = 65_535;

/// The transfer counts a copy of `len` units is split into.
pub(crate) fn chunks(len: usize) -> impl Iterator<Item = usize> {
    let full = len / MAX_COUNT;
    let rest = len % MAX_COUNT;
    core::iter::repeat_n(MAX_COUNT, full).chain((rest != 0).then_some(rest))
}

/// How a byte range lies on cache lines: the partial line at each end (if any) and the whole lines
/// between.
#[derive(Debug, PartialEq, Eq)]
pub(crate) struct EdgeLines {
    pub head: Option<usize>,
    pub tail: Option<usize>,
    pub whole: Range<usize>,
}

/// The `line`-byte cache lines `[addr, addr + len)` touches, split into the partial lines at its
/// edges and the whole lines between. Only whole lines may be invalidated alone; a partial line
/// also holds data outside the range and must be cleaned first.
pub(crate) fn edge_lines(addr: usize, len: usize, line: usize) -> EdgeLines {
    let end = addr + len;
    let head_line = addr - addr % line;
    let tail_line = end - end % line;
    let head = (addr % line != 0).then_some(head_line);
    let tail = (end % line != 0 && Some(tail_line) != head).then_some(tail_line);
    let first_whole = addr.next_multiple_of(line);
    let whole = if first_whole < tail_line {
        first_whole..tail_line
    } else {
        first_whole..first_whole
    };
    EdgeLines { head, tail, whole }
}

mod sealed {
    pub trait Word {}
    pub trait Channel {}
}

/// A unit of DMA transfer: `u8`, `u16` or `u32`.
#[allow(private_bounds)]
pub trait Word: sealed::Word + Copy + 'static {
    /// DMTMD.SZ (17.2.10): 0 = 8 bits, 1 = 16 bits, 2 = 32 bits.
    const SIZE: u8;
}

macro_rules! word {
    ($t:ty, $sz:expr) => {
        impl sealed::Word for $t {}
        impl Word for $t {
            const SIZE: u8 = $sz;
        }
    };
}
word!(u8, 0);
word!(u16, 1);
word!(u32, 2);

/// One of this core's DMAC channels.
#[allow(private_bounds)]
pub trait Channel: sealed::Channel + PeripheralType + 'static {
    /// The channel number, 0–7.
    fn number(&self) -> u8;
}

macro_rules! channel {
    ($name:ident, $n:expr) => {
        impl sealed::Channel for crate::peripherals::$name {}
        impl Channel for crate::peripherals::$name {
            fn number(&self) -> u8 {
                $n
            }
        }
    };
}
channel!(DMAC00, 0);
channel!(DMAC01, 1);
channel!(DMAC02, 2);
channel!(DMAC03, 3);
channel!(DMAC04, 4);
channel!(DMAC05, 5);
channel!(DMAC06, 6);
channel!(DMAC07, 7);

// DMTMD (17.2.10): MD 15:14 (00 normal), SZ 9:8, DCTG 1:0 (00 software, 01 interrupt/event).
const DMTMD_DCTG_EVENT: u16 = 0b01;
// DMAMD (17.2.12): SM 15:14 and DM 7:6, 00 fixed, 10 incremented.
const DMAMD_SM_INC: u16 = 0b10 << 14;
const DMAMD_DM_INC: u16 = 0b10 << 6;
// DMINT (17.2.11): DTIE, transfer end interrupt.
const DMINT_DTIE: u8 = 1 << 4;
// DMREQ (17.2.15): SWREQ, CLRS (keep SWREQ set until the transfer ends).
const DMREQ_SWREQ_HOLD: u8 = (1 << 0) | (1 << 4);
// DMSTS (17.2.16): DTIF, ACT.
const DMSTS_DTIF: u8 = 1 << 4;
const DMSTS_ACT: u8 = 1 << 7;
/// This core's ICU DELSRn (14.2): DMAC channel n's trigger event, at ICU + 0x280 + 4 × n.
const DELSR_OFFSET: usize = 0x280;
/// Polls waiting for a stopped channel to go idle.
const STOP_POLLS: u32 = 1_000_000;

fn regs(n: u8) -> pac::dmac::Dmac {
    // Safety: channel n's registers, 0x40 apart from DMAC00 (SVD).
    unsafe { pac::dmac::Dmac::from_ptr((pac::DMAC00.as_ptr() as usize + 0x40 * n as usize) as _) }
}

fn delsr(n: u8) -> *mut u32 {
    (pac::ICU.as_ptr() as usize + DELSR_OFFSET + 4 * n as usize) as *mut u32
}

static WAKERS: [AtomicWaker; 8] = [const { AtomicWaker::new() }; 8];
/// Which channel each NVIC slot's handler serves (0xFF: none).
static SLOT_CHANNEL: [AtomicU8; 96] = [const { AtomicU8::new(0xFF) }; 96];

/// Handler for a DMA channel's completion interrupt.
pub struct InterruptHandler;

impl<T: Interrupt> Handler<T> for InterruptHandler {
    unsafe fn on_interrupt() {
        let n = SLOT_CHANNEL[T::IRQ as usize].load(Ordering::Relaxed);
        if n < 8 {
            let r = regs(n);
            r.dmsts().modify(|s| s.0 &= !DMSTS_DTIF);
            WAKERS[n as usize].wake();
        }
        icu::clear(T::IRQ);
    }
}

/// A DMA channel of this core.
pub struct Dma<'d> {
    n: u8,
    _p: PhantomData<&'d ()>,
}

impl<'d> Dma<'d> {
    /// Take channel `ch` and bind its completion interrupt to `I`'s slot. Panics if this core's
    /// channel is already claimed.
    pub fn new<I: Interrupt>(ch: Peri<'d, impl Channel>, _irq: impl Binding<I, InterruptHandler> + 'd) -> Self {
        let n = ch.number();
        let core = Core::current();
        crate::claim::claim_or_panic(crate::claim::Resource::DmaChannel(n));
        // MSTPCRA.MSTPA22 (DMAC0, DTC0) or MSTPA23 (DMAC1, DTC1), 11.2.
        let mstp = 1 << (22 + core as u32);
        crate::shared::modify_mstp(crate::shared::MstpReg::A, |v| v & !mstp);
        pac::DMA0.dmast().write_value(pac::dma::regs::Dmast(1));

        SLOT_CHANNEL[I::IRQ as usize].store(n, Ordering::Relaxed);
        icu::bind(I::IRQ, Event(0x040 + 8 * core as u16 + n as u16));
        icu::clear(I::IRQ);
        cortex_m::peripheral::NVIC::unpend(I::IRQ);
        // Safety: InterruptHandler is bound to this slot.
        unsafe { cortex_m::peripheral::NVIC::unmask(I::IRQ) };
        Self { n, _p: PhantomData }
    }

    /// Copy `src` into `dst`. Panics if the lengths differ.
    pub async fn memcpy<W: Word>(&mut self, src: &[W], dst: &mut [W]) {
        assert_eq!(src.len(), dst.len(), "memcpy: lengths differ");
        let size = core::mem::size_of::<W>();
        let mut done = 0;
        for count in chunks(src.len()) {
            let s = src[done..].as_ptr() as u32;
            let d = dst[done..].as_mut_ptr() as u32;
            dcache_clean(s as usize, count * size);
            dcache_invalidate_preserving(d as usize, count * size);
            // Safety: s and d are inside src and dst, borrowed for the whole transfer.
            unsafe { self.transfer(W::SIZE, s, d, count, DMAMD_SM_INC | DMAMD_DM_INC, None) }.await;
            dcache_invalidate_after(d as usize, count * size);
            done += count;
        }
    }

    /// Read `dst.len()` units from the fixed address `src`, one per `request` event.
    ///
    /// # Safety
    ///
    /// `src` must be a readable register (or memory) of width `W` for the whole transfer.
    pub async unsafe fn read<W: Word>(&mut self, request: Event, src: *const W, dst: &mut [W]) {
        let size = core::mem::size_of::<W>();
        let mut done = 0;
        for count in chunks(dst.len()) {
            let d = dst[done..].as_mut_ptr() as u32;
            dcache_invalidate_preserving(d as usize, count * size);
            unsafe { self.transfer(W::SIZE, src as u32, d, count, DMAMD_DM_INC, Some(request)) }.await;
            dcache_invalidate_after(d as usize, count * size);
            done += count;
        }
    }

    /// Write `src` to the fixed address `dst`, one unit per `request` event.
    ///
    /// # Safety
    ///
    /// `dst` must be a writable register (or memory) of width `W` for the whole transfer.
    pub async unsafe fn write<W: Word>(&mut self, request: Event, src: &[W], dst: *mut W) {
        let size = core::mem::size_of::<W>();
        let mut done = 0;
        for count in chunks(src.len()) {
            let s = src[done..].as_ptr() as u32;
            dcache_clean(s as usize, count * size);
            unsafe { self.transfer(W::SIZE, s, dst as u32, count, DMAMD_SM_INC, Some(request)) }.await;
            done += count;
        }
    }

    /// One normal-mode transfer of `count` (1..=65 535) units; software-started without `event`.
    async unsafe fn transfer(&mut self, sz: u8, src: u32, dst: u32, count: usize, amd: u16, event: Option<Event>) {
        let n = self.n;
        let r = regs(n);
        stop(n);
        r.dmsar().write_value(src);
        r.dmdar().write_value(dst);
        r.dmcra().write_value(pac::dmac::regs::Dmcra(count as u32));
        let dctg = if event.is_some() { DMTMD_DCTG_EVENT } else { 0 };
        r.dmtmd().write_value(pac::dmac::regs::Dmtmd(((sz as u16) << 8) | dctg));
        r.dmamd().write_value(pac::dmac::regs::Dmamd(amd));
        r.dmint().write_value(pac::dmac::regs::Dmint(DMINT_DTIE));
        r.dmsts().write_value(pac::dmac::regs::Dmsts(0));
        if let Some(e) = event {
            // Safety: this core's DELSRn for this channel.
            unsafe { delsr(n).write_volatile(e.0 as u32 & 0x3FF) };
        }
        cortex_m::asm::dsb();

        let guard = OnDrop::new(|| stop(n));
        r.dmcnt().write_value(pac::dmac::regs::Dmcnt(1));
        if event.is_none() {
            r.dmreq().write_value(pac::dmac::regs::Dmreq(DMREQ_SWREQ_HOLD));
        }
        poll_fn(|cx| {
            WAKERS[n as usize].register(cx.waker());
            // DTE clears itself when the count runs out (17.2.14).
            if r.dmcnt().read().0 & 1 == 0 {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
        guard.defuse();
        stop(n);
    }
}

impl Drop for Dma<'_> {
    fn drop(&mut self) {
        stop(self.n);
        crate::claim::release(crate::claim::Resource::DmaChannel(self.n));
    }
}

/// Stop channel `n`: transfers off, wait until idle, trigger unlinked, flags cleared.
fn stop(n: u8) {
    let r = regs(n);
    r.dmreq().write_value(pac::dmac::regs::Dmreq(0));
    r.dmcnt().write_value(pac::dmac::regs::Dmcnt(0));
    let _ = (0..STOP_POLLS).any(|_| r.dmsts().read().0 & DMSTS_ACT == 0);
    // Safety: this core's DELSRn for this channel.
    unsafe { delsr(n).write_volatile(0) };
    r.dmsts().write_value(pac::dmac::regs::Dmsts(0));
}

const LINE: usize = 32;

fn with_scb(f: impl FnOnce(&mut cortex_m::peripheral::SCB)) {
    if Core::current() == Core::Cpu0 && cortex_m::peripheral::SCB::dcache_enabled() {
        let mut cp = unsafe { cortex_m::Peripherals::steal() };
        f(&mut cp.SCB);
    }
}

/// Write `[addr, addr + len)` back from the M85 D-cache so the DMA reads what the CPU wrote.
pub(crate) fn dcache_clean(addr: usize, len: usize) {
    if len == 0 {
        return;
    }
    with_scb(|scb| scb.clean_dcache_by_address(addr, len));
}

/// Before the DMA writes `[addr, addr + len)`: lines it only partly covers are cleaned and
/// invalidated (their other bytes reach SRAM first), whole lines invalidated.
pub(crate) fn dcache_invalidate_preserving(addr: usize, len: usize) {
    if len == 0 {
        return;
    }
    let e = edge_lines(addr, len, LINE);
    with_scb(|scb| {
        for l in [e.head, e.tail].into_iter().flatten() {
            scb.clean_invalidate_dcache_by_address(l, LINE);
        }
        if !e.whole.is_empty() {
            // Safety: whole lines inside the destination, which the DMA overwrites.
            unsafe { scb.invalidate_dcache_by_address(e.whole.start, e.whole.len()) };
        }
    });
}

/// After the DMA wrote `[addr, addr + len)`: drop any line the CPU may have speculatively fetched
/// during the transfer. The edge lines' other bytes are in SRAM (cleaned before the transfer).
pub(crate) fn dcache_invalidate_after(addr: usize, len: usize) {
    if len == 0 {
        return;
    }
    let e = edge_lines(addr, len, LINE);
    let start = e.head.unwrap_or(e.whole.start);
    let end = e.tail.map(|t| t + LINE).unwrap_or(e.whole.end.max(start));
    // Safety: the destination's lines; their bytes outside it were written back before the transfer.
    with_scb(|scb| unsafe { scb.invalidate_dcache_by_address(start, end - start) });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chunking() {
        assert_eq!(chunks(100_000).collect::<std::vec::Vec<_>>(), [65_535, 34_465]);
        assert_eq!(chunks(0).count(), 0);
        assert_eq!(chunks(65_535).collect::<std::vec::Vec<_>>(), [65_535]);
    }

    #[test]
    fn edge_lines() {
        let e = super::edge_lines(0x2000_0010, 0x40, 32);
        assert_eq!(e.head, Some(0x2000_0000));
        assert_eq!(e.tail, Some(0x2000_0040));
        assert_eq!(e.whole, 0x2000_0020..0x2000_0040);
    }
}

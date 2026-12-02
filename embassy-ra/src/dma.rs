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
use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};
use core::task::Poll;

use core::mem::DropGuard;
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

pub(crate) mod sealed {
    pub trait Word {
        /// The word, zero-extended (for a 32-bit data register).
        fn to_u32(self) -> u32;
        /// The word's low bits of a 32-bit data register.
        fn from_u32(v: u32) -> Self;
    }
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
        impl sealed::Word for $t {
            fn to_u32(self) -> u32 {
                self as u32
            }
            fn from_u32(v: u32) -> Self {
                v as $t
            }
        }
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

use pac::dmac::regs::{Dmamd, Dmcra, Dmtmd};

/// DMTMD (17.2.10): transfer unit size code `sz` (SZ), started by an event (DCTG = 01) or by
/// software (00), in normal mode (MD = 00) or in repeat mode (MD = 01, DTS = 10: no repeat area,
/// the counter reloads and the addresses run on; TKP).
fn dmtmd(sz: u8, event: bool, repeat: bool) -> Dmtmd {
    let mut v = Dmtmd(0);
    v.set_sz(sz);
    v.set_dctg(if event { 0b01 } else { 0b00 });
    if repeat {
        v.set_md(0b01);
        v.set_dts(0b10);
        v.set_tkp(true);
    }
    v
}

/// DMAMD (17.2.12): source and destination addresses incremented (SM / DM = 10) or fixed (00).
fn dmamd(src_inc: bool, dst_inc: bool) -> Dmamd {
    let mut v = Dmamd(0);
    v.set_sm(if src_inc { 0b10 } else { 0b00 });
    v.set_dm(if dst_inc { 0b10 } else { 0b00 });
    v
}

/// DMAMD for a ring: the ring side incremented within an extended repeat area of 2^`area` bytes
/// (SARA / DARA, Table 17.2), the register side fixed.
fn dmamd_ring(ring_is_source: bool, area: u8) -> Dmamd {
    let mut v = dmamd(ring_is_source, !ring_is_source);
    if ring_is_source {
        v.set_sara(area);
    } else {
        v.set_dara(area);
    }
    v
}

/// DMCRA in block mode (17.2.8): `units` in both the block size and the count (1024 is 0).
fn dmcra_block(units: usize) -> Dmcra {
    let l = (units & 0x3FF) as u16;
    let mut v = Dmcra(0);
    v.set_dmcrah(l);
    v.set_dmcral(l);
    v
}

/// Polls waiting for a stopped channel to go idle.
const STOP_POLLS: u32 = 1_000_000;

/// DMAC channel `n`'s registers. A `match`, not a table, so the compiler can make it arithmetic
/// (the channels are evenly spaced) instead of a load.
#[inline(always)]
fn regs(n: u8) -> pac::dmac::Dmac {
    match n {
        0 => pac::DMAC00,
        1 => pac::DMAC01,
        2 => pac::DMAC02,
        3 => pac::DMAC03,
        4 => pac::DMAC04,
        5 => pac::DMAC05,
        6 => pac::DMAC06,
        _ => pac::DMAC07,
    }
}

/// This core's ICU DELSRn (14.2.18): DMAC channel n's trigger event.
fn delsr(n: u8) -> pac::common::Reg<pac::icu::regs::Delsr, pac::common::RW> {
    pac::ICU.delsr(n as usize)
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
            // Clear and count as one step: a reader at a higher priority never sees the flag
            // cleared but not yet counted.
            cortex_m::interrupt::free(|_| {
                if r.dmsts().read().dtif() {
                    r.dmsts().modify(|w| w.set_dtif(false));
                    // A ring finished a half (repeat mode with TKP: the transfer end of each repeat).
                    HALVES[n as usize].fetch_add(1, Ordering::Release);
                }
            });
            WAKERS[n as usize].wake();
            // A paired ring stopped by a transfer error gets no interrupts of its own: wake its
            // waiter from here so it sees the stop.
            let q = PARTNER[n as usize].load(Ordering::Relaxed);
            if q < 8 && !channel_running(q) {
                WAKERS[q as usize].wake();
            }
        }
        icu::clear(T::IRQ);
    }
}

/// A DMA channel of this core.
pub struct Dma<'d> {
    n: u8,
    slot: crate::pac::Interrupt,
    event: Event,
    /// A running ring: its event claim, the ring's bus address, length, unit size, and whether the
    /// ring is the source (TX) or the destination (RX).
    ring: Option<RingState>,
    _p: PhantomData<&'d ()>,
}

struct RingState {
    _event: EventClaim,
    base: u32,
    len: usize,
    size: usize,
    source: bool,
    /// The handler's 32-bit half count, extended to 64 bits.
    ext: core::cell::Cell<Extend>,
    /// The last count returned: counts never go back.
    last: core::cell::Cell<u64>,
}

/// Each channel's paired ring channel (0xFF: none), see [`ring_pair`].
static PARTNER: [AtomicU8; 8] = [const { AtomicU8::new(0xFF) }; 8];

/// Pair the rings of channels `a` and `b` (two directions of one stream): each one's interrupt
/// wakes the other's waiter if the other has stopped. Unpaired when either ring stops.
pub(crate) fn ring_pair(a: u8, b: u8) {
    PARTNER[a as usize].store(b, Ordering::Relaxed);
    PARTNER[b as usize].store(a, Ordering::Relaxed);
}

fn ring_unpair(n: u8) {
    let q = PARTNER[n as usize].swap(0xFF, Ordering::Relaxed);
    if q < 8 {
        let _ = PARTNER[q as usize].compare_exchange(n, 0xFF, Ordering::Relaxed, Ordering::Relaxed);
    }
}

/// Ring halves per channel, counted by the handler.
static HALVES: [AtomicU32; 8] = [const { AtomicU32::new(0) }; 8];

/// A 32-bit counter extended to 64 bits, seen often enough (within 2^31 increments).
#[derive(Clone, Copy, Default)]
pub(crate) struct Extend {
    raw: u32,
    full: u64,
}

impl Extend {
    /// Take a newer raw value and return it extended.
    pub(crate) fn update(&mut self, raw: u32) -> u64 {
        self.full = self.at(raw);
        self.raw = raw;
        self.full
    }

    /// A raw value near the last one (before or after it), extended.
    pub(crate) fn at(&self, raw: u32) -> u64 {
        self.full.wrapping_add(raw.wrapping_sub(self.raw) as i32 as i64 as u64)
    }
}

/// A ring's unit count from its completed halves (DTIF) and the index its address is at: the
/// count at or after `halves × len/2` whose index matches. (At a half's end the address may show
/// the next index before the flag is seen; that's `halves × len/2 + len/2`, which is right.)
pub(crate) fn ring_position(halves: u64, index: usize, len: usize) -> u64 {
    let b = halves * (len / 2) as u64;
    b + ((index + len - (b % len as u64) as usize) % len) as u64
}

/// A running ring's raw state, read while it's quiet ([`ring_quiesce`]).
#[derive(Clone, Copy, Default)]
pub(crate) struct RingSnap {
    pub halves: u32,
    pub addr: u32,
}

/// Snapshot channel `n`'s ring: its half count (one pending in DTIF included) and the ring-side
/// address (DMSAR if the ring is the source). Call with the channel quiet.
pub(crate) fn ring_snapshot(n: u8, ring_is_source: bool) -> RingSnap {
    let r = regs(n);
    cortex_m::interrupt::free(|_| {
        let f = r.dmsts().read().dtif();
        RingSnap {
            halves: HALVES[n as usize].load(Ordering::Acquire) + f as u32,
            addr: if ring_is_source {
                r.dmsar().read()
            } else {
                r.dmdar().read()
            },
        }
    })
}

/// Wait until channel `n` has no transfer running and no request pending.
pub(crate) fn ring_quiesce(n: u8) {
    let r = regs(n);
    let quiet = || !r.dmsts().read().act() && !delsr(n).read().ir();
    if !(0..STOP_POLLS).any(|_| quiet()) {
        panic!("embassy-ra: DMA channel {} did not go quiet", n);
    }
}

/// Whether channel `n` is enabled (DMCNT.DTE): a transfer error clears it (17.5).
pub(crate) fn channel_running(n: u8) -> bool {
    regs(n).dmcnt().read().dte()
}

/// Re-enable a ring channel `n` that a transfer error stopped (17.5: DTE and DELSRn cleared, the
/// address and count registers as they were), triggered by `request` again.
pub(crate) fn ring_rearm(n: u8, request: Event) {
    if !channel_running(n) {
        delsr(n).write(|w| w.set_dels(request.0));
        cortex_m::asm::dsb();
        regs(n).dmcnt().write(|w| w.set_dte(true));
    }
}

impl RingState {
    /// The ring index a bus address is at.
    fn index(&self, addr: u32) -> usize {
        (addr.wrapping_sub(self.base) as usize / self.size) % self.len
    }
}

/// A ring side fell behind the other by more than the ring.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Overflow;

/// The data between a ring's writer and its reader, from their total unit counts: at most `len`,
/// and never negative, else the faster side lapped the slower one.
pub(crate) fn ring_distance(writer: u64, reader: u64, len: usize) -> Result<usize, Overflow> {
    match writer.checked_sub(reader) {
        Some(d) if d <= len as u64 => Ok(d as usize),
        _ => Err(Overflow),
    }
}

impl<'d> Dma<'d> {
    /// Take channel `ch` and bind its completion interrupt to `I`'s slot. Panics if this core's
    /// channel is already claimed.
    pub fn new<I: Interrupt>(ch: Peri<'d, impl Channel>, _irq: impl Binding<I, InterruptHandler> + 'd) -> Self {
        let n = ch.number();
        let core = Core::current();
        crate::claim::claim_or_panic(crate::claim::Resource::DmaChannel(n));
        // DMAC0 and DTC0, or DMAC1 and DTC1 (one module-stop bit per pair, 11.2).
        crate::shared::set_module_stop(crate::shared::Module::dmac(core), false);
        pac::DMA0.dmast().write(|w| w.set_dmst(true));

        SLOT_CHANNEL[I::IRQ as usize].store(n, Ordering::Relaxed);
        let event = Event(0x040 + 8 * core as u16 + n as u16);
        icu::bind(I::IRQ, event);
        icu::clear(I::IRQ);
        cortex_m::peripheral::NVIC::unpend(I::IRQ);
        // Safety: InterruptHandler is bound to this slot.
        unsafe { cortex_m::peripheral::NVIC::unmask(I::IRQ) };
        Self {
            n,
            slot: I::IRQ,
            event,
            ring: None,
            _p: PhantomData,
        }
    }

    /// Start a free-running ring: `len` units of `W` (a power of two, 2–2048, the ring aligned to
    /// its size in bytes) moved one per `request` event between the fixed register at `reg` and the
    /// ring at `ring` (both bus addresses), forever. Repeat mode (17.3.1.2) with no repeat area and
    /// TKP (17.3.3.2): the transfer-end interrupt comes after every `len / 2` units and the transfer
    /// never stops; the ring's address wraps in its extended repeat area (17.2.12, Table 17.2).
    ///
    /// # Safety
    ///
    /// The ring and the register stay valid while it runs (until [`Self::stop_ring`] or drop); the
    /// caller keeps the D-cache coherent with the ring.
    pub(crate) unsafe fn start_ring<W: Word>(
        &mut self,
        request: Event,
        reg: u32,
        ring: u32,
        len: usize,
        ring_is_source: bool,
    ) {
        let bytes = len * core::mem::size_of::<W>();
        assert!(
            len.is_power_of_two() && (2..=2048).contains(&len) && ring as usize % bytes == 0,
            "embassy-ra: a DMA ring is a power of two from 2 to 2048 units, aligned to its size"
        );
        self.ring = None;
        let n = self.n;
        let r = regs(n);
        stop(n);
        let claim = EventClaim::new(request);
        HALVES[n as usize].store(0, Ordering::Relaxed);
        let (src, dst) = if ring_is_source { (ring, reg) } else { (reg, ring) };
        r.dmsar().write_value(src);
        r.dmdar().write_value(dst);
        r.dmcra().write_value(dmcra_block(len / 2));
        r.dmcrb().write(|w| {
            w.set_dmcrbh(1);
            w.set_dmcrbl(1);
        });
        r.dmtmd().write_value(dmtmd(W::SIZE, true, true));
        r.dmamd()
            .write_value(dmamd_ring(ring_is_source, bytes.trailing_zeros() as u8));
        r.dmint().write(|w| w.set_dtie(true));
        r.dmsts().write(|_| {});
        delsr(n).write(|w| w.set_dels(request.0));
        cortex_m::asm::dsb();
        r.dmcnt().write(|w| w.set_dte(true));
        self.ring = Some(RingState {
            _event: claim,
            base: ring,
            len,
            size: core::mem::size_of::<W>(),
            source: ring_is_source,
            ext: Default::default(),
            last: Default::default(),
        });
    }

    /// This channel's number (0–7).
    pub(crate) fn channel(&self) -> u8 {
        self.n
    }

    /// The units the running ring has moved since it started (a 64-bit count that never goes
    /// back). Read so that a half ending between the reads (or one the handler hasn't counted yet)
    /// is seen.
    pub(crate) fn ring_count(&self) -> u64 {
        let Some(s) = &self.ring else { return 0 };
        let r = regs(self.n);
        let (h, addr) = loop {
            let h = HALVES[self.n as usize].load(Ordering::Acquire);
            let f1 = r.dmsts().read().dtif();
            let addr = if s.source { r.dmsar().read() } else { r.dmdar().read() };
            let f2 = r.dmsts().read().dtif();
            if f1 == f2 && HALVES[self.n as usize].load(Ordering::Acquire) == h {
                break (h + f1 as u32, addr);
            }
        };
        let mut ext = s.ext.get();
        let halves = ext.update(h);
        s.ext.set(ext);
        let count = ring_position(halves, s.index(addr), s.len).max(s.last.get());
        s.last.set(count);
        count
    }

    /// The count at a [`RingSnap`] of this channel's ring.
    pub(crate) fn count_at(&self, snap: RingSnap) -> u64 {
        let Some(s) = &self.ring else { return 0 };
        ring_position(s.ext.get().at(snap.halves), s.index(snap.addr), s.len)
    }

    /// Register `cx`'s waker for the ring's halves.
    pub(crate) fn ring_waker(&self, cx: &core::task::Context<'_>) {
        WAKERS[self.n as usize].register(cx.waker());
    }

    /// Stop the ring, if one runs.
    pub(crate) fn stop_ring(&mut self) {
        if self.ring.take().is_some() {
            ring_unpair(self.n);
            stop(self.n);
        }
    }

    /// Copy `src` into `dst`. Panics if the lengths differ.
    ///
    /// With the M85 D-cache on, the CPU copies the units in cache lines `dst` only partly covers,
    /// and the DMA copies the whole lines between: the DMA never writes a line that also holds
    /// bytes outside `dst`, which other code may be writing meanwhile.
    pub async fn memcpy<W: Word>(&mut self, src: &[W], dst: &mut [W]) {
        assert_eq!(src.len(), dst.len(), "memcpy: lengths differ");
        let size = core::mem::size_of::<W>();
        let (lo, hi) = if dcache_on() {
            let e = edge_lines(dst.as_ptr() as usize, dst.len() * size, LINE);
            let base = dst.as_ptr() as usize;
            if e.whole.is_empty() {
                (dst.len(), dst.len())
            } else {
                ((e.whole.start - base) / size, (e.whole.end - base) / size)
            }
        } else {
            (0, dst.len())
        };
        dst[..lo].copy_from_slice(&src[..lo]);
        dst[hi..].copy_from_slice(&src[hi..]);

        let mut done = lo;
        for count in chunks(hi - lo) {
            let s = src[done..].as_ptr() as usize;
            let d = dst[done..].as_mut_ptr() as usize;
            dcache_clean(s, count * size);
            // Whole lines of dst only: nothing else lives in them.
            dcache_invalidate_lines(d, count * size);
            // Safety: s and d are inside src and dst, borrowed for the whole transfer.
            // Whole lines of dst again afterwards (and if the copy is dropped part way): the CPU
            // may have fetched them speculatively while the DMA wrote.
            let after = || dcache_invalidate_lines(d, count * size);
            unsafe {
                self.transfer(
                    W::SIZE,
                    bus_addr(s),
                    bus_addr(d),
                    count,
                    dmamd(true, true),
                    None,
                    &after,
                )
            }
            .await;
            done += count;
        }
    }

    /// Read `dst.len()` units from the fixed address `src`, one per `request` event.
    ///
    /// At most 65 535 units: the normal-mode counter is 16 bits (17.2.8), and moving to a next
    /// count takes longer than a fast event period, so a longer stream would drop events. Panics
    /// beyond that. The `request` event is claimed for the duration (a bound event, or another
    /// transfer's trigger, makes it panic).
    ///
    /// # Safety
    ///
    /// `src` must be a readable register (or memory) of width `W` for the whole transfer. With the
    /// M85 D-cache on, nothing may write bytes that share a cache line with `dst` while it runs.
    /// The `request` event's interrupt must go to this core (it does unless the other core bound it).
    pub async unsafe fn read<W: Word>(&mut self, request: Event, src: *const W, dst: &mut [W]) {
        if dst.is_empty() {
            return;
        }
        check_event_paced_len(dst.len());
        let size = core::mem::size_of::<W>();
        let d = dst.as_mut_ptr() as usize;
        let len = dst.len() * size;
        let _event = EventClaim::new(request);
        dcache_invalidate_preserving(d, len);
        let after = || dcache_invalidate_after(d, len);
        unsafe {
            self.transfer(
                W::SIZE,
                bus_addr(src as usize),
                bus_addr(d),
                dst.len(),
                dmamd(false, true),
                Some(request),
                &after,
            )
        }
        .await;
    }

    /// Write `src` to the fixed address `dst`, one unit per `request` event. `src` may hold at most
    /// 65 535 units (see [`Dma::read`]).
    ///
    /// # Safety
    ///
    /// `dst` must be a writable register (or memory) of width `W` for the whole transfer. The
    /// `request` event's interrupt must go to this core (it does unless the other core bound it).
    pub async unsafe fn write<W: Word>(&mut self, request: Event, src: &[W], dst: *mut W) {
        if src.is_empty() {
            return;
        }
        check_event_paced_len(src.len());
        let s = src.as_ptr() as usize;
        let _event = EventClaim::new(request);
        dcache_clean(s, src.len() * core::mem::size_of::<W>());
        unsafe {
            self.transfer(
                W::SIZE,
                bus_addr(s),
                bus_addr(dst as usize),
                src.len(),
                dmamd(true, false),
                Some(request),
                &|| {},
            )
        }
        .await;
    }

    /// An event-paced transfer of `count` (1..=65 535) units of `W` between bus addresses, each
    /// incremented or fixed, one unit per `request` event, with no cache maintenance: the caller
    /// does it. The event is claimed for the duration.
    ///
    /// # Safety
    ///
    /// As [`Dma::read`] and [`Dma::write`] for both ends, and the caller keeps the M85 D-cache
    /// coherent with any memory end.
    pub(crate) async unsafe fn paced<W: Word>(
        &mut self,
        request: Event,
        src: u32,
        src_inc: bool,
        dst: u32,
        dst_inc: bool,
        count: usize,
    ) {
        if count == 0 {
            return;
        }
        check_event_paced_len(count);
        let _event = EventClaim::new(request);
        let amd = dmamd(src_inc, dst_inc);
        unsafe { self.transfer(W::SIZE, src, dst, count, amd, Some(request), &|| {}) }.await;
    }

    /// One normal-mode transfer of `count` (1..=65 535) units; software-started without `event`.
    /// `after` runs once the channel has stopped, whether the transfer completed or was dropped.
    #[allow(clippy::too_many_arguments)]
    async unsafe fn transfer(
        &mut self,
        sz: u8,
        src: u32,
        dst: u32,
        count: usize,
        amd: Dmamd,
        event: Option<Event>,
        after: &dyn Fn(),
    ) {
        let n = self.n;
        let r = regs(n);
        stop(n);
        r.dmsar().write_value(src);
        r.dmdar().write_value(dst);
        r.dmcra().write(|w| w.set_dmcral(count as u16));
        r.dmtmd().write_value(dmtmd(sz, event.is_some(), false));
        r.dmamd().write_value(amd);
        r.dmint().write(|w| w.set_dtie(true));
        r.dmsts().write(|_| {});
        if let Some(e) = event {
            delsr(n).write(|w| w.set_dels(e.0));
        }
        cortex_m::asm::dsb();

        let guard = DropGuard::new((), |()| {
            stop(n);
            after();
        });
        r.dmcnt().write(|w| w.set_dte(true));
        if event.is_none() {
            // DMREQ (17.2.15): SWREQ, with CLRS keeping it set until the transfer ends.
            r.dmreq().write(|w| {
                w.set_swreq(true);
                w.set_clrs(true);
            });
        }
        poll_fn(|cx| {
            WAKERS[n as usize].register(cx.waker());
            // DTE clears itself when the count runs out (17.2.14).
            if !r.dmcnt().read().dte() {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
        DropGuard::dismiss(guard);
        stop(n);
        after();
    }
}

/// Event-paced transfers are limited to one normal-mode count.
pub(crate) fn event_paced_len_ok(len: usize) -> bool {
    len <= MAX_COUNT
}

fn check_event_paced_len(len: usize) {
    assert!(
        event_paced_len_ok(len),
        "embassy-ra: event-paced DMA is limited to 65 535 units (one transfer count); a longer stream would drop events between counts"
    );
}

/// The claim on an event-paced transfer's trigger event, released when the transfer ends or is
/// dropped.
struct EventClaim(Event);

impl EventClaim {
    fn new(e: Event) -> Self {
        crate::claim::claim_or_panic(crate::claim::Resource::Event(e.0));
        Self(e)
    }
}

impl Drop for EventClaim {
    fn drop(&mut self) {
        crate::claim::release_own(crate::claim::Resource::Event(self.0.0));
    }
}

impl Drop for Dma<'_> {
    /// Stop the channel and give back everything `new` took: the channel, the slot and its event.
    fn drop(&mut self) {
        ring_unpair(self.n);
        stop(self.n);
        cortex_m::peripheral::NVIC::mask(self.slot);
        icu::unbind(self.slot, self.event);
        icu::clear(self.slot);
        cortex_m::peripheral::NVIC::unpend(self.slot);
        SLOT_CHANNEL[self.slot as usize].store(0xFF, Ordering::Relaxed);
        crate::claim::release_own(crate::claim::Resource::DmaChannel(self.n));
    }
}

/// Stop channel `n`: transfers off, wait until idle, trigger unlinked, flags cleared.
fn stop(n: u8) {
    let r = regs(n);
    r.dmreq().write(|_| {});
    r.dmcnt().write(|_| {});
    // The buffers' borrows end after this; a channel still active could keep writing them.
    if !(0..STOP_POLLS).any(|_| !r.dmsts().read().act()) {
        panic!("embassy-ra: DMA channel {} did not stop", n);
    }
    delsr(n).write(|_| {});
    r.dmsts().write(|_| {});
}

use crate::cache::LINE;

/// The address a bus master (DMAC, DTC) uses for `addr` as this core sees it. The cores' TCMs are
/// only reachable from other masters through their system-bus aliases (User's Manual Table 15.3):
/// CPU0 ITCM 0x0000_0000 and DTCM 0x2000_0000 (128 KB each) at 0x2800_0000 and 0x2802_0000; CPU1
/// CTCM 0x0000_0000 and STCM 0x2000_0000 (64 KB each) at 0x2A00_0000 and 0x2A01_0000. (The CPU1
/// aliases are from the table and not yet exercised on hardware.)
pub(crate) fn bus_addr(addr: usize) -> u32 {
    let a = addr as u32;
    let (tcm_size, itcm_alias, dtcm_alias) = match Core::current() {
        Core::Cpu0 => (0x2_0000, 0x2800_0000, 0x2802_0000),
        Core::Cpu1 => (0x1_0000, 0x2A00_0000, 0x2A01_0000),
    };
    if a < tcm_size {
        itcm_alias + a
    } else if (0x2000_0000..0x2000_0000 + tcm_size).contains(&a) {
        dtcm_alias + (a - 0x2000_0000)
    } else {
        a
    }
}

pub(crate) fn dcache_on() -> bool {
    Core::current() == Core::Cpu0 && crate::cache::dcache_enabled()
}

/// Invalidate the cache lines covering `[addr, addr + len)`, which hold only data a DMA wrote and
/// the CPU never writes (a DMA ring aligned to whole lines).
pub(crate) fn dcache_invalidate_dma_lines(addr: usize, len: usize) {
    if len == 0 {
        return;
    }
    let start = addr & !(LINE - 1);
    let end = (addr + len).next_multiple_of(LINE);
    dcache_invalidate_lines(start, end - start);
}

/// Invalidate `[addr, addr + len)`, which must be whole cache lines that nothing else uses.
fn dcache_invalidate_lines(addr: usize, len: usize) {
    if dcache_on() {
        // Safety: whole lines belonging to a DMA destination only.
        unsafe { crate::cache::invalidate(addr, len) };
    }
}

/// Write `[addr, addr + len)` (whole lines covering it) back from the M85 D-cache so the DMA
/// reads what the CPU wrote.
pub(crate) fn dcache_clean(addr: usize, len: usize) {
    if dcache_on() {
        crate::cache::clean(addr, len);
    }
}

/// Before the DMA writes `[addr, addr + len)`: lines it only partly covers are cleaned and
/// invalidated (their other bytes reach SRAM first), whole lines invalidated.
pub(crate) fn dcache_invalidate_preserving(addr: usize, len: usize) {
    if len == 0 || !dcache_on() {
        return;
    }
    let e = edge_lines(addr, len, LINE);
    for l in [e.head, e.tail].into_iter().flatten() {
        crate::cache::clean_invalidate(l, LINE);
    }
    // Safety: whole lines inside the destination, which the DMA overwrites.
    unsafe { crate::cache::invalidate(e.whole.start, e.whole.len()) };
}

/// After the DMA wrote `[addr, addr + len)`: drop any line the CPU may have speculatively fetched
/// during the transfer. The edge lines' other bytes are in SRAM (cleaned before the transfer).
pub(crate) fn dcache_invalidate_after(addr: usize, len: usize) {
    if len == 0 || !dcache_on() {
        return;
    }
    let e = edge_lines(addr, len, LINE);
    let start = e.head.unwrap_or(e.whole.start);
    let end = e.tail.map(|t| t + LINE).unwrap_or(e.whole.end.max(start));
    // Safety: the destination's lines; their bytes outside it were written back before the transfer.
    unsafe { crate::cache::invalidate(start, end - start) };
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The DMAC mode words equal what the bit-constant code before the PAC conversion wrote
    /// (DMTMD: MD 15:14, DTS 13:12, TKP 10, SZ 9:8, DCTG 1:0; DMAMD: SM 15:14, SARA 12:8, DM 7:6,
    /// DARA 4:0; DMCRA: DMCRAH 25:16, DMCRAL 15:0).
    #[test]
    fn dmac_values() {
        for sz in [0u8, 1, 2] {
            assert_eq!(dmtmd(sz, false, false).0, (sz as u16) << 8);
            assert_eq!(dmtmd(sz, true, false).0, (sz as u16) << 8 | 0b01);
            assert_eq!(
                dmtmd(sz, true, true).0,
                0b01 << 14 | 0b10 << 12 | 1 << 10 | (sz as u16) << 8 | 0b01
            );
        }
        assert_eq!(dmamd(false, false).0, 0);
        assert_eq!(dmamd(true, false).0, 0b10 << 14);
        assert_eq!(dmamd(false, true).0, 0b10 << 6);
        assert_eq!(dmamd(true, true).0, 0b10 << 14 | 0b10 << 6);
        for area in [1u8, 6, 12, 16] {
            assert_eq!(dmamd_ring(true, area).0, 0b10 << 14 | (area as u16) << 8);
            assert_eq!(dmamd_ring(false, area).0, 0b10 << 6 | area as u16);
        }
        for len in [2usize, 64, 1024, 2048] {
            let l = ((len / 2) & 0x3FF) as u32;
            assert_eq!(dmcra_block(len / 2).0, l << 16 | l);
        }
    }

    #[test]
    fn ring_positions() {
        // Ring of 64 units, blocks (DTIF) every 32: the count is the one at or after
        // halves × 32 whose index matches the address.
        assert_eq!(super::ring_position(0, 0, 64), 0);
        assert_eq!(super::ring_position(0, 31, 64), 31);
        assert_eq!(super::ring_position(0, 32, 64), 32, "block end, DTIF not yet seen");
        assert_eq!(super::ring_position(1, 32, 64), 32);
        assert_eq!(super::ring_position(3, 100 % 64, 64), 100);
        assert_eq!(super::ring_position(4, 0, 64), 128);
        assert_eq!(super::ring_position(4, 63, 64), 191);
    }

    #[test]
    fn halves_extend_past_u32() {
        // The handler's 32-bit counter, extended: increments carry across the u32 wrap.
        let mut e = super::Extend::default();
        assert_eq!(e.update(5), 5);
        assert_eq!(e.update(0x8000_0000), 0x8000_0000);
        assert_eq!(e.update(u32::MAX), u32::MAX as u64);
        assert_eq!(e.update(3), (1u64 << 32) + 3);
        // A snapshot taken just before the last update maps to its own (earlier) value.
        assert_eq!(e.at(u32::MAX - 1), u32::MAX as u64 - 1);
        assert_eq!(e.at(4), (1u64 << 32) + 4);
    }

    #[test]
    fn ring_distance_counts() {
        assert_eq!(super::ring_distance(10, 4, 8), Ok(6));
        assert_eq!(super::ring_distance(4, 4, 8), Ok(0));
        assert_eq!(super::ring_distance(12, 4, 8), Ok(8));
        assert_eq!(super::ring_distance(13, 4, 8), Err(Overflow));
        // A reader ahead of the writer: the other side lapped it.
        assert_eq!(super::ring_distance(3, 4, 8), Err(Overflow));
    }

    #[test]
    fn chunking() {
        assert_eq!(chunks(100_000).collect::<std::vec::Vec<_>>(), [65_535, 34_465]);
        assert_eq!(chunks(0).count(), 0);
        assert_eq!(chunks(65_535).collect::<std::vec::Vec<_>>(), [65_535]);
    }

    #[test]
    fn edge_lines_more_cases() {
        // Inside one line.
        let e = super::edge_lines(0x2000_0004, 8, 32);
        assert_eq!((e.head, e.tail, e.whole.is_empty()), (Some(0x2000_0000), None, true));
        // Fully aligned.
        let e = super::edge_lines(0x2000_0000, 0x40, 32);
        assert_eq!((e.head, e.tail, e.whole), (None, None, 0x2000_0000..0x2000_0040));
        // Start aligned, end not.
        let e = super::edge_lines(0x2000_0000, 0x30, 32);
        assert_eq!(
            (e.head, e.tail, e.whole),
            (None, Some(0x2000_0020), 0x2000_0000..0x2000_0020)
        );
        // End aligned, start not.
        let e = super::edge_lines(0x2000_0008, 0x38, 32);
        assert_eq!(
            (e.head, e.tail, e.whole),
            (Some(0x2000_0000), None, 0x2000_0020..0x2000_0040)
        );
        // Across one boundary, no whole line.
        let e = super::edge_lines(0x2000_0018, 0x10, 32);
        assert_eq!(
            (e.head, e.tail, e.whole.is_empty()),
            (Some(0x2000_0000), Some(0x2000_0020), true)
        );
    }

    #[test]
    fn event_paced_len_limit() {
        assert!(event_paced_len_ok(65_535));
        assert!(!event_paced_len_ok(65_536));
    }

    #[test]
    fn edge_lines() {
        let e = super::edge_lines(0x2000_0010, 0x40, 32);
        assert_eq!(e.head, Some(0x2000_0000));
        assert_eq!(e.tail, Some(0x2000_0040));
        assert_eq!(e.whole, 0x2000_0020..0x2000_0040);
    }
}

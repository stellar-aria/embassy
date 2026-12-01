//! Inter-processor communication between the M85 and the M33 (User's Manual section 3, IPC).
//!
//! Each core has its own copy of this driver. It offers:
//! - **signals** 0–7: [`Ipc::signal`] raises IRQn on the other core, and [`Ipc::wait`] completes
//!   once the other core has signalled `n`;
//! - **words**: [`Ipc::send`] / [`Ipc::recv`] through the message FIFO towards the other core.
//!
//! Register groups are per destination: IPC0* for interrupts and FIFO 00 towards CPU0, IPC1*
//! towards CPU1, 0x40 apart. A core reads and clears its own group (STA0, RXD0, CLR0) and writes
//! the other's (ISET0, TXD0). IRQ0–7 and FIFO 0 share one interrupt, the ICU event `IPC_IRQ0`
//! (Table 14.5, 0x05B); on each core's ICU it is that core's incoming IRQ0.
//!
//! The handler never blocks or allocates: it clears and records signals, and moves received words
//! into a fixed ring. If the ring is full it masks the slot until `recv` drains it, so a FIFO word
//! is never dropped.

use core::marker::PhantomData;
use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};
use core::task::Poll;

use embassy_hal_internal::drop::OnDrop;
use embassy_sync::waitqueue::AtomicWaker;

use crate::cpu::Core;
use crate::icu::{self, Event, Iel};
use crate::interrupt::typelevel::{Binding, Handler, Interrupt};
use crate::pac;

/// `IPC_IRQ0` (Table 14.5).
pub const EVENT: Event = Event(0x05B);

// Per-destination register group: IPCiSTA0 at 0xC0 + 0x40 × i, then ISET0, TXD0, RXD0, CLR0.
const GROUP_BASE: usize = 0xC0;
const GROUP_STRIDE: usize = 0x40;
const STA: usize = 0x0;
const ISET: usize = 0x4;
const TXD: usize = 0x8;
const RXD: usize = 0xC;
const CLR: usize = 0x10;

// IPCiSTA0: IRQ0–7 in 7:0, RDY (receive data ready) 16, FULL 17.
const STA_IRQ_MASK: u32 = 0xFF;
const STA_RDY: u32 = 1 << 16;
const STA_FULL: u32 = 1 << 17;
const STA_RERR: u32 = 1 << 24;
const STA_FERR: u32 = 1 << 25;

fn reg(core: Core, offset: usize) -> *mut u32 {
    (pac::IPC.as_ptr() as usize + GROUP_BASE + GROUP_STRIDE * core as usize + offset) as *mut u32
}

fn read(core: Core, offset: usize) -> u32 {
    // Safety: an IPC register (User's Manual 3.2).
    unsafe { reg(core, offset).read_volatile() }
}

fn write(core: Core, offset: usize, v: u32) {
    // Safety: an IPC register (User's Manual 3.2).
    unsafe { reg(core, offset).write_volatile(v) }
}

const RING: usize = 16;

struct State {
    signal_wakers: [AtomicWaker; 8],
    pending: AtomicU8,
    rx_waker: AtomicWaker,
    /// Received words; `head` and `tail` count up forever (wrapping), indices mod RING.
    ring: [AtomicU32; RING],
    head: AtomicU32,
    tail: AtomicU32,
}

static STATE: State = State {
    signal_wakers: [const { AtomicWaker::new() }; 8],
    pending: AtomicU8::new(0),
    rx_waker: AtomicWaker::new(),
    ring: [const { AtomicU32::new(0) }; RING],
    head: AtomicU32::new(0),
    tail: AtomicU32::new(0),
};

static ERRORS: AtomicU32 = AtomicU32::new(0);
/// The handler masked the slot because the ring was full.
static MASKED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
/// Signals a task is waiting for (one waiter per signal).
static WAITING: AtomicU8 = AtomicU8::new(0);

/// Move words from this core's FIFO into the ring while there is room. Returns whether it moved
/// any, and whether it stopped because the ring is full. Runs in the handler, or in a critical
/// section from `recv`.
fn drain(me: Core) -> (bool, bool) {
    let mut got = false;
    while read(me, STA) & STA_RDY != 0 {
        let head = STATE.head.load(Ordering::Relaxed);
        let tail = STATE.tail.load(Ordering::Acquire);
        if head.wrapping_sub(tail) as usize >= RING {
            return (got, true);
        }
        STATE.ring[head as usize % RING].store(read(me, RXD), Ordering::Relaxed);
        STATE.head.store(head.wrapping_add(1), Ordering::Release);
        got = true;
    }
    (got, false)
}

/// Handler for the slot IPC is bound to.
pub struct InterruptHandler;

impl<T: Interrupt> Handler<T> for InterruptHandler {
    unsafe fn on_interrupt() {
        // Clear the slot's IR first: anything that arrives while this runs raises it again.
        icu::clear(T::IRQ);
        // While the ring is full the FIFO's level request would re-enter at once: stop taking the
        // slot until recv makes room. wait() and recv() poll the hardware themselves meanwhile.
        if poll_hw(Core::current()) {
            cortex_m::peripheral::NVIC::mask(T::IRQ);
            MASKED.store(true, Ordering::Release);
        }
    }
}

/// Everything incoming on this core's register group: signals (record, clear, wake), errors (count,
/// clear) and FIFO words (into the ring). Returns whether the ring is full with words still
/// waiting. Runs in the handler, or in a critical section from `wait` / `recv`.
fn poll_hw(me: Core) -> bool {
    let sta = read(me, STA);
    let irq = sta & STA_IRQ_MASK;
    if irq != 0 {
        write(me, CLR, irq);
        STATE.pending.fetch_or(irq as u8, Ordering::AcqRel);
        for n in 0..8 {
            if irq & (1 << n) != 0 {
                STATE.signal_wakers[n].wake();
            }
        }
    }
    // RERR (24): read while empty; FERR (25): written while full. Cleared by RCLR/FCLR (same bits).
    let errs = sta & (STA_RERR | STA_FERR);
    if errs != 0 {
        write(me, CLR, errs);
        ERRORS.fetch_add(errs.count_ones(), Ordering::Relaxed);
    }
    let (got, full) = drain(me);
    if got {
        STATE.rx_waker.wake();
    }
    full
}

/// The receive buffer is full on the other core's side (or [`Ipc::try_send`] found the FIFO full).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Full;

/// IPC to the other core.
pub struct Ipc<'d> {
    me: Core,
    other: Core,
    slot: Iel,
    _p: PhantomData<&'d ()>,
}

impl<'d> Ipc<'d> {
    /// Bind `IPC_IRQ0` to `I`'s slot on this core and start taking signals and words.
    pub fn new<I: Interrupt>(
        _ipc: embassy_hal_internal::Peri<'d, crate::peripherals::IPC>,
        _irq: impl Binding<I, InterruptHandler> + 'd,
    ) -> Self {
        let me = Core::current();
        icu::bind(I::IRQ, EVENT);
        icu::clear(I::IRQ);
        cortex_m::peripheral::NVIC::unpend(I::IRQ);
        // Safety: InterruptHandler is bound to this slot (the Binding proves it).
        unsafe { cortex_m::peripheral::NVIC::unmask(I::IRQ) };
        Self {
            me,
            other: me.other(),
            slot: I::IRQ,
            _p: PhantomData,
        }
    }

    /// Raise signal `n` (0–7) on the other core.
    pub fn signal(&self, n: u8) {
        assert!(n < 8, "IPC signals are 0-7");
        write(self.other, ISET, 1 << n);
    }

    /// Wait until the other core has signalled `n` (0–7) since the last `wait(n)` returned.
    ///
    /// One task at a time may wait for a given signal (a second concurrent waiter panics): each
    /// signal has one waker.
    pub async fn wait(&self, n: u8) {
        assert!(n < 8, "IPC signals are 0-7");
        let bit = 1u8 << n;
        if WAITING.fetch_or(bit, Ordering::AcqRel) & bit != 0 {
            panic!("embassy-ra: two tasks waiting for IPC signal {}", n);
        }
        let _waiting = OnDrop::new(|| {
            WAITING.fetch_and(!bit, Ordering::AcqRel);
        });
        let me = self.me;
        core::future::poll_fn(|cx| {
            STATE.signal_wakers[n as usize].register(cx.waker());
            if STATE.pending.load(Ordering::Acquire) & bit == 0 {
                // The slot may be masked (ring full): look at the hardware directly.
                critical_section::with(|_| poll_hw(me));
            }
            if STATE.pending.fetch_and(!bit, Ordering::AcqRel) & bit != 0 {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await
    }

    /// Put `w` into the FIFO towards the other core, or `Err(Full)` if it is full.
    pub fn try_send(&self, w: u32) -> Result<(), Full> {
        // The other core's group: its STA0.FULL, its TXD0.
        if read(self.other, STA) & STA_FULL != 0 {
            return Err(Full);
        }
        write(self.other, TXD, w);
        Ok(())
    }

    /// Put `w` into the FIFO towards the other core, yielding while it is full.
    pub async fn send(&self, w: u32) {
        while self.try_send(w).is_err() {
            embassy_futures::yield_now().await;
        }
    }

    /// The next word the other core sent.
    pub async fn recv(&mut self) -> u32 {
        core::future::poll_fn(|cx| {
            STATE.rx_waker.register(cx.waker());
            let tail = STATE.tail.load(Ordering::Relaxed);
            if STATE.head.load(Ordering::Acquire) == tail {
                // Nothing buffered: take anything still waiting in the FIFO (a word the handler
                // left there while the ring was full raises no new interrupt).
                critical_section::with(|_| poll_hw(self.me));
                if STATE.head.load(Ordering::Acquire) == tail {
                    return Poll::Pending;
                }
            }
            let w = STATE.ring[tail as usize % RING].load(Ordering::Relaxed);
            STATE.tail.store(tail.wrapping_add(1), Ordering::Release);
            // There is room again. If the handler masked the slot while the ring was full, take the
            // FIFO's interrupt again and run the handler once for anything that arrived meanwhile.
            if MASKED.swap(false, Ordering::AcqRel) {
                // Safety: the handler is bound to this slot.
                unsafe { cortex_m::peripheral::NVIC::unmask(self.slot) };
                cortex_m::peripheral::NVIC::pend(self.slot);
            }
            Poll::Ready(w)
        })
        .await
    }

    /// FIFO errors seen on this core's receive side (a write into a full FIFO, a read of an empty
    /// one), counted by the handler, which clears them.
    pub fn errors(&self) -> u32 {
        ERRORS.load(Ordering::Relaxed)
    }

    /// This core.
    pub fn core(&self) -> Core {
        self.me
    }
}

impl Drop for Ipc<'_> {
    /// Stop taking IPC interrupts and give back the slot.
    fn drop(&mut self) {
        cortex_m::peripheral::NVIC::mask(self.slot);
        icu::unbind(self.slot, EVENT);
        icu::clear(self.slot);
        cortex_m::peripheral::NVIC::unpend(self.slot);
    }
}

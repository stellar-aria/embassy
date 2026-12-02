//! The `embassy-usb-driver` implementation shared by USBFS and USBHS (sections 36 and 37: the same
//! pipe-based controller; the per-instance parts are in `fs.rs` and `hs.rs`).
//!
//! Registers are reached by offset from the instance's base: the offsets used here are the same on
//! both (36.2, 37.2). The interrupt handler reads each status register, clears what it saw
//! (write 0 to clear, 1 elsewhere) and latches it into the instance's `State`, then wakes the task
//! waiting for it; the tasks never race the handler for a status bit.

use core::future::poll_fn;
use core::marker::PhantomData;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, Ordering};
use core::task::Poll;

use embassy_hal_internal::Peri;
use embassy_sync::waitqueue::AtomicWaker;
use embassy_usb_driver::{
    Direction, EndpointAddress, EndpointAllocError, EndpointError, EndpointInfo, EndpointType, Event, Unsupported,
};

use super::pipes::{Allocator, Pid, PipePlan, Speed, pid_writes, w0c};
use super::{Instance, VbusPin};
use crate::gpio::{Drive, PeripheralPin};
use crate::icu;
use crate::interrupt::typelevel::{Binding, Handler, Interrupt};

// Register offsets (36.2 / 37.2).
pub(crate) const SYSCFG: usize = 0x000;
pub(crate) const DVSTCTR0: usize = 0x008;
pub(crate) const CFIFO: usize = 0x014;
pub(crate) const CFIFOSEL: usize = 0x020;
pub(crate) const CFIFOCTR: usize = 0x022;
pub(crate) const INTENB0: usize = 0x030;
pub(crate) const INTENB1: usize = 0x032;
pub(crate) const BRDYENB: usize = 0x036;
pub(crate) const NRDYENB: usize = 0x038;
pub(crate) const BEMPENB: usize = 0x03A;
pub(crate) const INTSTS0: usize = 0x040;
pub(crate) const INTSTS1: usize = 0x042;
pub(crate) const BRDYSTS: usize = 0x046;
pub(crate) const BEMPSTS: usize = 0x04A;
pub(crate) const USBADDR: usize = 0x050;
pub(crate) const USBREQ: usize = 0x054;
pub(crate) const USBVAL: usize = 0x056;
pub(crate) const USBINDX: usize = 0x058;
pub(crate) const USBLENG: usize = 0x05A;
pub(crate) const DCPCFG: usize = 0x05C;
pub(crate) const DCPMAXP: usize = 0x05E;
pub(crate) const DCPCTR: usize = 0x060;
pub(crate) const PIPESEL: usize = 0x064;
pub(crate) const PIPECFG: usize = 0x068;
pub(crate) const PIPEBUF: usize = 0x06A;
pub(crate) const PIPEMAXP: usize = 0x06C;
pub(crate) const PIPEPERI: usize = 0x06E;
/// PIPEnCTR, n = 1–9: 0x070 + 2 × (n − 1) (pipes 6–9 at 0x07A–0x080 follow on).
pub(crate) const fn pipectr(n: u8) -> usize {
    0x070 + 2 * (n as usize - 1)
}

// SYSCFG (36.2.1 / 37.2.1).
pub(crate) const SYSCFG_USBE: u16 = 1 << 0;
pub(crate) const SYSCFG_DPRPU: u16 = 1 << 4;
// INTSTS0 (36.2.16).
const STS0_VALID: u16 = 1 << 3;
const STS0_VBSTS: u16 = 1 << 7;
const STS0_BRDY: u16 = 1 << 8;
const STS0_BEMP: u16 = 1 << 10;
const STS0_CTRT: u16 = 1 << 11;
const STS0_DVST: u16 = 1 << 12;
const STS0_RESM: u16 = 1 << 14;
const STS0_VBINT: u16 = 1 << 15;
// INTENB0 (36.2.12).
const ENB0: u16 = (1 << 8) | (1 << 10) | (1 << 11) | (1 << 12) | (1 << 14) | (1 << 15);
// DCPCTR / PIPEnCTR (36.2.35–36).
const CTR_PID: u16 = 0b11;
const CTR_CCPL: u16 = 1 << 2;
const CTR_PBUSY: u16 = 1 << 5;
const CTR_SQCLR: u16 = 1 << 8;
const CTR_ACLRM: u16 = 1 << 9;
const CTR_BSTS: u16 = 1 << 15;
// CFIFOSEL / CFIFOCTR (36.2.7–9).
const SEL_ISEL: u16 = 1 << 5;
const CTR_FRDY: u16 = 1 << 13;
pub(crate) const CTR_BCLR: u16 = 1 << 14;
pub(crate) const CTR_BVAL: u16 = 1 << 15;
// DVSTCTR0.WKUP (36.2.3).
const DVSTCTR0_WKUP: u16 = 1 << 8;
/// Polls before a FIFO or pipe wait counts as stuck.
const POLLS: u32 = 1_000_000;

/// A controller's registers, by offset from its base.
#[derive(Clone, Copy)]
pub struct Regs(pub usize);

impl Regs {
    pub(crate) fn read(self, off: usize) -> u16 {
        // Safety: a 16-bit register of this USB controller.
        unsafe { ((self.0 + off) as *const u16).read_volatile() }
    }
    pub(crate) fn write(self, off: usize, v: u16) {
        // Safety: as above.
        unsafe { ((self.0 + off) as *mut u16).write_volatile(v) }
    }
    pub(crate) fn modify(self, off: usize, f: impl FnOnce(u16) -> u16) {
        self.write(off, f(self.read(off)))
    }
    pub(crate) fn read8(self, off: usize) -> u8 {
        // Safety: a byte lane of a FIFO port.
        unsafe { ((self.0 + off) as *const u8).read_volatile() }
    }
    pub(crate) fn write8(self, off: usize, v: u8) {
        // Safety: as above.
        unsafe { ((self.0 + off) as *mut u8).write_volatile(v) }
    }
    pub(crate) fn read32(self, off: usize) -> u32 {
        // Safety: a 32-bit FIFO port.
        unsafe { ((self.0 + off) as *const u32).read_volatile() }
    }
    pub(crate) fn write32(self, off: usize, v: u32) {
        // Safety: as above.
        unsafe { ((self.0 + off) as *mut u32).write_volatile(v) }
    }
}

fn spin(what: &str, done: impl Fn() -> bool) {
    if !(0..POLLS).any(|_| done()) {
        panic!("embassy-ra: USB {} timed out", what);
    }
}

/// What the interrupt handler latched for the tasks, per controller.
pub struct State {
    bus_waker: AtomicWaker,
    ep0_waker: AtomicWaker,
    pipe_wakers: [AtomicWaker; 10],
    /// INTSTS0 events seen: VBINT, RESM, DVST, CTRT, VALID (their INTSTS0 bit positions).
    events: AtomicU16,
    /// DVSQ at the last DVST; CTSQ at the last CTRT.
    dvsq: AtomicU8,
    ctsq: AtomicU8,
    /// Per-pipe BRDY and BEMP seen (bit n = pipe n).
    brdy: AtomicU16,
    bemp: AtomicU16,
    /// Pipes enabled by `endpoint_set_enabled` (bit n).
    enabled: AtomicU16,
    /// The bus is up (between `Bus::enable` and `Bus::disable`).
    running: AtomicBool,
}

impl State {
    pub(crate) const fn new() -> Self {
        Self {
            bus_waker: AtomicWaker::new(),
            ep0_waker: AtomicWaker::new(),
            pipe_wakers: [const { AtomicWaker::new() }; 10],
            events: AtomicU16::new(0),
            dvsq: AtomicU8::new(0),
            ctsq: AtomicU8::new(0),
            brdy: AtomicU16::new(0),
            bemp: AtomicU16::new(0),
            enabled: AtomicU16::new(0),
            running: AtomicBool::new(false),
        }
    }

    fn take(&self, bits: u16) -> u16 {
        self.events.fetch_and(!bits, Ordering::AcqRel) & bits
    }
}

/// The interrupt handler for a USB controller's main interrupt (USBFS_USBI, USBHS_USBIR).
pub struct InterruptHandler<T: Instance> {
    _p: PhantomData<T>,
}

impl<T: Instance, I: Interrupt> Handler<I> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        let r = T::regs();
        let s = T::state();
        let sts0 = r.read(INTSTS0);
        if sts0 & STS0_BRDY != 0 {
            let b = r.read(BRDYSTS) & r.read(BRDYENB);
            r.write(BRDYSTS, w0c(b));
            s.brdy.fetch_or(b, Ordering::AcqRel);
            wake_pipes(s, b);
        }
        if sts0 & STS0_BEMP != 0 {
            let b = r.read(BEMPSTS) & r.read(BEMPENB);
            r.write(BEMPSTS, w0c(b));
            s.bemp.fetch_or(b, Ordering::AcqRel);
            wake_pipes(s, b);
        }
        let ev = sts0 & (STS0_VBINT | STS0_RESM | STS0_DVST | STS0_CTRT | STS0_VALID);
        if ev != 0 {
            if ev & STS0_DVST != 0 {
                s.dvsq.store(((sts0 >> 4) & 7) as u8, Ordering::Release);
            }
            if ev & STS0_CTRT != 0 {
                s.ctsq.store((sts0 & 7) as u8, Ordering::Release);
            }
            r.write(INTSTS0, w0c(ev));
            s.events.fetch_or(ev, Ordering::AcqRel);
            if ev & (STS0_VBINT | STS0_RESM | STS0_DVST) != 0 {
                s.bus_waker.wake();
            }
            if ev & (STS0_CTRT | STS0_VALID) != 0 {
                s.ep0_waker.wake();
            }
        }
        // One read back before the ICU flag is cleared (14.4: the source must have negated).
        let _ = r.read(INTSTS0);
        icu::clear(I::IRQ);
    }
}

fn wake_pipes(s: &State, bits: u16) {
    for n in 0..10 {
        if bits & (1 << n) != 0 {
            if n == 0 {
                s.ep0_waker.wake();
            } else {
                s.pipe_wakers[n].wake();
            }
        }
    }
}

/// The USB device driver for controller `T`.
pub struct Driver<'d, T: Instance> {
    alloc: Allocator,
    plans: [Option<PipePlan>; 10],
    cap: Speed,
    vbus: Option<PeripheralPin<'d>>,
    pins: [PeripheralPin<'d>; 2],
    _p: PhantomData<&'d T>,
}

impl<'d, T: Instance> Driver<'d, T> {
    pub(crate) fn new_inner<I: Interrupt>(
        _peri: Peri<'d, T>,
        _irq: impl Binding<I, InterruptHandler<T>> + 'd,
        vbus: Option<PeripheralPin<'d>>,
        pins: [PeripheralPin<'d>; 2],
        cap: Speed,
    ) -> Self {
        crate::claim::claim_or_panic(crate::claim::Resource::Peripheral(T::INDEX));
        icu::bind(I::IRQ, T::EVENT);
        icu::clear(I::IRQ);
        cortex_m::peripheral::NVIC::unpend(I::IRQ);
        // Safety: InterruptHandler<T> is bound to this slot.
        unsafe { cortex_m::peripheral::NVIC::unmask(I::IRQ) };
        Self {
            alloc: Allocator::new(T::HS),
            plans: [None; 10],
            cap,
            vbus,
            pins,
            _p: PhantomData,
        }
    }

    fn alloc(
        &mut self,
        ep_type: EndpointType,
        dir: Direction,
        ep_addr: Option<EndpointAddress>,
        mps: u16,
        interval_ms: u8,
    ) -> Result<(PipePlan, EndpointInfo), EndpointAllocError> {
        let dir_in = dir == Direction::In;
        let plan = self
            .alloc
            .alloc(ep_type, dir_in, ep_addr.map(|a| a.index() as u8), mps, self.cap)?;
        self.plans[plan.pipe as usize] = Some(plan);
        let info = EndpointInfo {
            addr: EndpointAddress::from_parts(plan.epnum as usize, dir),
            ep_type,
            max_packet_size: mps,
            interval_ms,
        };
        Ok((plan, info))
    }
}

/// An endpoint of controller `T` in direction `D`.
pub struct Endpoint<'d, T: Instance, D> {
    plan: PipePlan,
    info: EndpointInfo,
    _p: PhantomData<(&'d T, D)>,
}

/// Marker types for [`Endpoint`].
pub enum In {}
pub enum Out {}

impl<'d, T: Instance> embassy_usb_driver::Driver<'d> for Driver<'d, T> {
    type EndpointOut = Endpoint<'d, T, Out>;
    type EndpointIn = Endpoint<'d, T, In>;
    type ControlPipe = ControlPipe<'d, T>;
    type Bus = Bus<'d, T>;

    fn alloc_endpoint_out(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Self::EndpointOut, EndpointAllocError> {
        let (plan, info) = self.alloc(ep_type, Direction::Out, ep_addr, max_packet_size, interval_ms)?;
        Ok(Endpoint {
            plan,
            info,
            _p: PhantomData,
        })
    }

    fn alloc_endpoint_in(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Self::EndpointIn, EndpointAllocError> {
        let (plan, info) = self.alloc(ep_type, Direction::In, ep_addr, max_packet_size, interval_ms)?;
        Ok(Endpoint {
            plan,
            info,
            _p: PhantomData,
        })
    }

    fn start(self, control_max_packet_size: u16) -> (Self::Bus, Self::ControlPipe) {
        (
            Bus {
                plans: self.plans,
                cap: self.cap,
                vbus: self.vbus,
                _pins: self.pins,
                power_reported: false,
                _p: PhantomData,
            },
            ControlPipe {
                mps: control_max_packet_size,
                nodata_in: false,
                _p: PhantomData,
            },
        )
    }
}

/// The bus side of the driver.
pub struct Bus<'d, T: Instance> {
    plans: [Option<PipePlan>; 10],
    cap: Speed,
    vbus: Option<PeripheralPin<'d>>,
    _pins: [PeripheralPin<'d>; 2],
    power_reported: bool,
    _p: PhantomData<&'d T>,
}

impl<'d, T: Instance> Bus<'d, T> {
    fn pipe_of(&self, ep: EndpointAddress) -> Option<PipePlan> {
        let dir_in = ep.direction() == Direction::In;
        self.plans
            .iter()
            .flatten()
            .find(|p| p.epnum as usize == ep.index() && p.dir_in == dir_in)
            .copied()
    }

    /// Bring the controller up to the point where VBUS can be read (clock, module, USBE), the
    /// pull-up still off.
    fn power_up(&mut self) {
        let s = T::state();
        if s.running.swap(true, Ordering::AcqRel) {
            return;
        }
        T::start(self.cap);
        let r = T::regs();
        r.write(
            INTSTS0,
            w0c(STS0_VBINT | STS0_RESM | STS0_DVST | STS0_CTRT | STS0_VALID),
        );
        r.write(INTSTS1, 0);
        r.write(INTENB1, 0);
        r.write(BRDYENB, 1);
        r.write(BEMPENB, 1);
        r.write(NRDYENB, 0);
        r.write(DCPCFG, 0);
        r.write(DCPMAXP, 64);
        r.write(INTENB0, ENB0);
    }

    fn vbus_present(&self) -> bool {
        if self.vbus.is_none() {
            return true;
        }
        // VBSTS read equal three times (36.2.16 VBINT).
        let r = T::regs();
        loop {
            let a = r.read(INTSTS0) & STS0_VBSTS;
            if r.read(INTSTS0) & STS0_VBSTS == a && r.read(INTSTS0) & STS0_VBSTS == a {
                return a != 0;
            }
        }
    }
}

impl<'d, T: Instance> embassy_usb_driver::Bus for Bus<'d, T> {
    async fn enable(&mut self) {
        self.power_up();
        T::attach();
    }

    async fn disable(&mut self) {
        trace!("usb: disable");
        let s = T::state();
        if s.running.swap(false, Ordering::AcqRel) {
            T::regs().modify(SYSCFG, |v| v & !SYSCFG_DPRPU);
            T::stop();
        }
        // Every endpoint ends: pending transfers return Disabled.
        s.enabled.store(0, Ordering::Release);
        for w in &s.pipe_wakers {
            w.wake();
        }
        s.ep0_waker.wake();
        self.power_reported = false;
    }

    async fn poll(&mut self) -> Event {
        let s = T::state();
        poll_fn(|cx| {
            s.bus_waker.register(cx.waker());
            if !self.power_reported {
                if self.vbus.is_some() {
                    self.power_up();
                }
                if self.vbus_present() {
                    self.power_reported = true;
                    return Poll::Ready(Event::PowerDetected);
                }
                return Poll::Pending;
            }
            let ev = s.take(STS0_VBINT | STS0_RESM | STS0_DVST);
            if ev & STS0_VBINT != 0 && self.vbus.is_some() && !self.vbus_present() {
                self.power_reported = false;
                return Poll::Ready(Event::PowerRemoved);
            }
            if ev & STS0_DVST != 0 {
                let dvsq = s.dvsq.load(Ordering::Acquire);
                if dvsq & 0b100 != 0 {
                    return Poll::Ready(Event::Suspend);
                }
                if dvsq == 0b001 {
                    // Bus reset: hardware NAKed every pipe and cleared the address (36.3.3.3).
                    s.enabled.store(0, Ordering::Release);
                    for w in &s.pipe_wakers {
                        w.wake();
                    }
                    T::after_reset();
                    return Poll::Ready(Event::Reset);
                }
            }
            if ev & STS0_RESM != 0 {
                return Poll::Ready(Event::Resume);
            }
            Poll::Pending
        })
        .await
    }

    fn endpoint_set_enabled(&mut self, ep: EndpointAddress, enabled: bool) {
        let Some(plan) = self.pipe_of(ep) else { return };
        let r = T::regs();
        let s = T::state();
        let n = plan.pipe;
        set_pid::<T>(n, Pid::Nak);
        if enabled {
            configure_pipe::<T>(&plan);
            r.modify(BRDYENB, |v| v | 1 << n);
            r.modify(BEMPENB, |v| v | 1 << n);
            set_pid::<T>(n, Pid::Buf);
            s.enabled.fetch_or(1 << n, Ordering::AcqRel);
        } else {
            s.enabled.fetch_and(!(1 << n), Ordering::AcqRel);
        }
        s.pipe_wakers[n as usize].wake();
    }

    fn endpoint_set_stalled(&mut self, ep: EndpointAddress, stalled: bool) {
        if ep.index() == 0 {
            set_pid_dcp::<T>(if stalled { Pid::Stall } else { Pid::Nak });
            return;
        }
        let Some(plan) = self.pipe_of(ep) else { return };
        let n = plan.pipe;
        if stalled {
            set_pid::<T>(n, Pid::Stall);
        } else {
            // ClearFeature(ENDPOINT_HALT): back to NAK, DATA0 (SQCLR), then running again
            // (36.3.4.7).
            set_pid::<T>(n, Pid::Nak);
            T::regs().modify(pipectr(n), |v| (v & CTR_PID) | CTR_SQCLR);
            if T::state().enabled.load(Ordering::Acquire) & (1 << n) != 0 {
                set_pid::<T>(n, Pid::Buf);
            }
        }
        T::state().pipe_wakers[n as usize].wake();
    }

    fn endpoint_is_stalled(&mut self, ep: EndpointAddress) -> bool {
        let off = match self.pipe_of(ep) {
            Some(p) if ep.index() != 0 => pipectr(p.pipe),
            _ => DCPCTR,
        };
        T::regs().read(off) & 0b10 != 0
    }

    async fn remote_wakeup(&mut self) -> Result<(), Unsupported> {
        let r = T::regs();
        if T::state().dvsq.load(Ordering::Acquire) & 0b100 == 0 {
            return Err(Unsupported);
        }
        r.modify(DVSTCTR0, |v| v | DVSTCTR0_WKUP);
        Ok(())
    }
}

/// The current PID of pipe `n` (1–9).
fn pid_of(v: u16) -> Pid {
    match v & CTR_PID {
        0 => Pid::Nak,
        1 => Pid::Buf,
        _ => Pid::Stall,
    }
}

/// Move pipe `n`'s PID to `to` by the allowed steps (36.2.35), waiting for PBUSY = 0 after a
/// software BUF → NAK.
fn set_pid<T: Instance>(n: u8, to: Pid) {
    let r = T::regs();
    let off = pipectr(n);
    let from = pid_of(r.read(off));
    for &v in pid_writes(from, to) {
        // SQCLR/SQSET/ACLRM written 0 (no effect / off).
        r.modify(off, |c| (c & !(CTR_PID | CTR_SQCLR | CTR_ACLRM)) | v);
    }
    if from == Pid::Buf && to == Pid::Nak {
        spin("pipe idle", || r.read(off) & CTR_PBUSY == 0);
    }
}

fn set_pid_dcp<T: Instance>(to: Pid) {
    let r = T::regs();
    let from = pid_of(r.read(DCPCTR));
    for &v in pid_writes(from, to) {
        r.modify(DCPCTR, |c| (c & !(CTR_PID | CTR_CCPL | CTR_SQCLR)) | v);
    }
}

/// Configure pipe `plan.pipe` (36.3.4.1): with PID = NAK and the pipe in no CURPIPE, PIPESEL then
/// PIPECFG / PIPEBUF / PIPEMAXP / PIPEPERI; ACLRM 1 → 0 clears its buffers; SQCLR starts DATA0.
fn configure_pipe<T: Instance>(plan: &PipePlan) {
    let r = T::regs();
    let n = plan.pipe;
    if r.read(CFIFOSEL) & 0xF == n as u16 {
        r.write(CFIFOSEL, T::MBW);
    }
    let ty: u16 = match plan.ep_type {
        EndpointType::Bulk => 0b01,
        EndpointType::Interrupt => 0b10,
        EndpointType::Isochronous => 0b11,
        EndpointType::Control => 0,
    };
    r.write(PIPESEL, n as u16);
    r.write(
        PIPECFG,
        ty << 14 | (plan.dblb as u16) << 9 | (plan.dir_in as u16) << 4 | plan.epnum as u16,
    );
    if T::HS {
        r.write(PIPEBUF, (plan.bufsize as u16) << 10 | plan.bufnmb as u16);
    }
    r.write(PIPEMAXP, plan.mps);
    r.write(PIPEPERI, 0);
    r.write(PIPESEL, 0);
    let off = pipectr(n);
    r.modify(off, |c| (c & CTR_PID) | CTR_ACLRM);
    cortex_m::asm::delay(200); // ≥ 100 ns (36.3.6)
    r.modify(off, |c| c & CTR_PID);
    r.modify(off, |c| (c & CTR_PID) | CTR_SQCLR);
    let s = T::state();
    s.brdy.fetch_and(!(1 << n), Ordering::AcqRel);
    s.bemp.fetch_and(!(1 << n), Ordering::AcqRel);
}

/// Select pipe `n` on CFIFO (`isel` for the DCP's direction) at the instance's width, and wait
/// until the port is ready (36.3.7: read CURPIPE back, then FRDY).
fn select_fifo<T: Instance>(n: u8, isel: bool) {
    let r = T::regs();
    let v = T::MBW | if isel { SEL_ISEL } else { 0 } | n as u16;
    r.write(CFIFOSEL, v);
    spin("FIFO select", || {
        r.read(CFIFOSEL) & (SEL_ISEL | 0xF) == v & (SEL_ISEL | 0xF)
    });
    spin("FIFO ready", || r.read(CFIFOCTR) & CTR_FRDY != 0);
}

/// Read the packet waiting in pipe `n` into `buf`: its length, or `BufferOverflow` if it doesn't
/// fit (the packet is dropped either way).
fn read_packet<T: Instance>(n: u8, buf: &mut [u8]) -> Result<usize, EndpointError> {
    cortex_m::interrupt::free(|_| {
        select_fifo::<T>(n, false);
        let r = T::regs();
        let len = (r.read(CFIFOCTR) & T::DTLN_MASK) as usize;
        if len == 0 || len > buf.len() {
            r.write(CFIFOCTR, CTR_BCLR);
            return if len == 0 {
                Ok(0)
            } else {
                Err(EndpointError::BufferOverflow)
            };
        }
        T::read_fifo(r, &mut buf[..len]);
        Ok(len)
    })
}

/// Write `data` (at most a packet) into pipe `n`'s buffer; a short packet (or ZLP) is sent with
/// BVAL, a full one goes by itself.
fn write_packet<T: Instance>(n: u8, isel: bool, data: &[u8], mps: usize) {
    cortex_m::interrupt::free(|_| {
        select_fifo::<T>(n, isel);
        let r = T::regs();
        if data.is_empty() {
            r.write(CFIFOCTR, CTR_BVAL);
            return;
        }
        T::write_fifo(r, data);
        if data.len() < mps {
            r.write(CFIFOCTR, CTR_BVAL);
        }
    })
}

impl<'d, T: Instance, D> embassy_usb_driver::Endpoint for Endpoint<'d, T, D> {
    fn info(&self) -> &EndpointInfo {
        &self.info
    }

    async fn wait_enabled(&mut self) {
        let n = self.plan.pipe;
        let s = T::state();
        poll_fn(|cx| {
            s.pipe_wakers[n as usize].register(cx.waker());
            if s.enabled.load(Ordering::Acquire) & (1 << n) != 0 {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await
    }
}

/// Wait until pipe `n`'s buffer is ready (BSTS = 1: data to read, or room to write) or the pipe is
/// disabled.
async fn wait_ready<T: Instance>(n: u8) -> Result<(), EndpointError> {
    let s = T::state();
    let r = T::regs();
    poll_fn(|cx| {
        s.pipe_wakers[n as usize].register(cx.waker());
        if s.enabled.load(Ordering::Acquire) & (1 << n) == 0 {
            trace!("usb: pipe {} disabled", n);
            return Poll::Ready(Err(EndpointError::Disabled));
        }
        s.brdy.fetch_and(!(1 << n), Ordering::AcqRel);
        if r.read(pipectr(n)) & CTR_BSTS != 0 {
            Poll::Ready(Ok(()))
        } else {
            Poll::Pending
        }
    })
    .await
}

impl<'d, T: Instance> embassy_usb_driver::EndpointOut for Endpoint<'d, T, Out> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        let n = self.plan.pipe;
        wait_ready::<T>(n).await?;
        read_packet::<T>(n, buf)
    }
}

impl<'d, T: Instance> embassy_usb_driver::EndpointIn for Endpoint<'d, T, In> {
    async fn write(&mut self, buf: &[u8]) -> Result<(), EndpointError> {
        let mps = self.plan.mps as usize;
        if buf.len() > mps {
            return Err(EndpointError::BufferOverflow);
        }
        let n = self.plan.pipe;
        wait_ready::<T>(n).await?;
        write_packet::<T>(n, false, buf, mps);
        Ok(())
    }
}

/// The control pipe (the DCP, 36.3.9).
pub struct ControlPipe<'d, T: Instance> {
    mps: u16,
    /// An IN request with wLength 0 the stack answered without calling the driver: embassy-usb's
    /// `data_in_transfer` sends no chunk for empty data, and this hardware needs CCPL for the
    /// status stage. Completed at the next `setup()` unless rejected first.
    nodata_in: bool,
    _p: PhantomData<&'d T>,
}

// CTSQ stages (36.2.16): 001 read data, 010 read status, 011 write data, 100 write status,
// 101 no-data status, 110 sequence error, 000 idle / end.
const CTSQ_NODATA: u8 = 0b101;

impl<'d, T: Instance> ControlPipe<'d, T> {
    /// Wait for one of the DCP's buffer events (`bemp` for IN, else BRDY) or a new SETUP.
    async fn wait_dcp(&self, bemp: bool) -> Result<(), EndpointError> {
        let s = T::state();
        poll_fn(|cx| {
            s.ep0_waker.register(cx.waker());
            if !s.running.load(Ordering::Acquire) {
                return Poll::Ready(Err(EndpointError::Disabled));
            }
            if s.events.load(Ordering::Acquire) & STS0_VALID != 0 {
                // A new SETUP: the transfer in progress is over (36.3.9.2).
                return Poll::Ready(Err(EndpointError::Disabled));
            }
            let flags = if bemp { &s.bemp } else { &s.brdy };
            if flags.fetch_and(!1, Ordering::AcqRel) & 1 != 0 {
                Poll::Ready(Ok(()))
            } else {
                Poll::Pending
            }
        })
        .await
    }

    /// Answer an IN request with wLength 0: as a no-data request (CCPL) if the hardware staged it
    /// so (CTSQ 101), else as a control read with an empty data packet, which is the host's status
    /// stage (a zero-length IN).
    fn finish_nodata_in(&self) {
        let ctsq = T::state().ctsq.load(Ordering::Acquire);
        trace!("usb: no-data IN, ctsq {}", ctsq);
        if ctsq == CTSQ_NODATA {
            self.complete();
        } else {
            write_packet::<T>(0, true, &[], self.mps as usize);
            set_pid_dcp::<T>(Pid::Buf);
        }
    }

    /// Finish the status stage: PID = BUF with CCPL = 1 (36.3.9.2).
    fn complete(&self) {
        let r = T::regs();
        set_pid_dcp::<T>(Pid::Buf);
        r.modify(DCPCTR, |c| (c & CTR_PID) | CTR_CCPL);
    }
}

impl<'d, T: Instance> embassy_usb_driver::ControlPipe for ControlPipe<'d, T> {
    fn max_packet_size(&self) -> usize {
        self.mps as usize
    }

    async fn setup(&mut self) -> [u8; 8] {
        if core::mem::take(&mut self.nodata_in) {
            self.finish_nodata_in();
        }
        let s = T::state();
        poll_fn(|cx| {
            s.ep0_waker.register(cx.waker());
            if s.take(STS0_VALID) != 0 {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
        let r = T::regs();
        // The request (36.2.22–25), read from the registers, not the FIFO.
        let req = r.read(USBREQ).to_le_bytes();
        let val = r.read(USBVAL).to_le_bytes();
        let idx = r.read(USBINDX).to_le_bytes();
        let len = r.read(USBLENG).to_le_bytes();
        s.brdy.fetch_and(!1, Ordering::AcqRel);
        s.bemp.fetch_and(!1, Ordering::AcqRel);
        self.nodata_in = req[0] & 0x80 != 0 && len == [0, 0];
        trace!("usb: setup {:x}, ctsq {}", req, s.ctsq.load(Ordering::Relaxed));
        [req[0], req[1], val[0], val[1], idx[0], idx[1], len[0], len[1]]
    }

    async fn data_out(&mut self, buf: &mut [u8], first: bool, _last: bool) -> Result<usize, EndpointError> {
        if first {
            // Receive direction, then let the host send.
            T::regs().write(CFIFOSEL, T::MBW);
            set_pid_dcp::<T>(Pid::Buf);
        }
        self.wait_dcp(false).await?;
        read_packet::<T>(0, buf)
    }

    async fn data_in(&mut self, data: &[u8], _first: bool, last: bool) -> Result<(), EndpointError> {
        let s = T::state();
        self.nodata_in = false;
        if data.is_empty() && last && s.ctsq.load(Ordering::Acquire) == CTSQ_NODATA {
            // No data stage (wLength 0): just the status stage.
            self.complete();
            return Ok(());
        }
        write_packet::<T>(0, true, data, self.mps as usize);
        set_pid_dcp::<T>(Pid::Buf);
        self.wait_dcp(true).await?;
        if last {
            // The host's status stage (a zero-length OUT) is ACKed once CCPL is set.
            self.complete();
        }
        Ok(())
    }

    async fn accept(&mut self) {
        self.nodata_in = false;
        self.complete();
    }

    async fn reject(&mut self) {
        self.nodata_in = false;
        set_pid_dcp::<T>(Pid::Stall);
    }

    async fn accept_set_address(&mut self, addr: u8) {
        // SET_ADDRESS is answered by the hardware (36.3.9.2(4)); USBADDR holds the result.
        let _ = (addr, T::regs().read(USBADDR));
    }
}

/// [`Driver`] construction helpers used by `fs.rs`/`hs.rs`.
pub(crate) fn vbus_pin<'d, T: Instance>(pin: Peri<'d, impl VbusPin<T>>) -> PeripheralPin<'d> {
    let psel = pin.psel();
    PeripheralPin::new(pin, psel, Drive::Low)
}

#[allow(unused)]
fn _assert_flags() {
    let _ = (SYSCFG, INTSTS1, NRDYENB);
}

//! The `embassy-usb-driver` implementation shared by USBFS and USBHS (sections 36 and 37: the same
//! pipe-based controller; the per-instance parts are in `fs.rs` and `hs.rs`).
//!
//! Registers are reached through the PAC: the operations the driver needs are written once over a
//! PAC module ([`common_ops`]) and expanded for `pac::usbfs` and `pac::usbhs`, which ra-data gives
//! the same shape. The interrupt handler reads each status register, clears what it saw
//! (write 0 to clear, 1 elsewhere) and latches it into the instance's `State`, then wakes the task
//! waiting for it; the tasks never race the handler for a status bit.

use core::future::poll_fn;
use core::marker::PhantomData;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, Ordering};
use core::task::Poll;

use embassy_hal_internal::Peri;
use embassy_sync::waitqueue::AtomicWaker;
use embassy_usb_driver::{
    Direction, EndpointAddress, EndpointAllocError, EndpointConfig, EndpointDisabledError, EndpointError, EndpointInfo,
    EndpointType, Event, Unsupported,
};

use super::pipes::{Allocator, Pid, PipePlan, Speed, pid_writes, valid_ep0_mps};
use super::{Instance, VbusPin};
use crate::gpio::{Drive, PeripheralPin};
use crate::icu;
use crate::interrupt::typelevel::{Binding, Handler, Interrupt};

/// Events the interrupt handler latches for the tasks (the driver's own encoding, not register
/// bits): INTSTS0's VBINT, RESM, DVST, CTRT and VALID (36.2.16).
pub(crate) const EV_VBINT: u16 = 1 << 0; // raw-reg: the driver's own event bits, not register bits
pub(crate) const EV_RESM: u16 = 1 << 1; // raw-reg: the driver's own event bits, not register bits
pub(crate) const EV_DVST: u16 = 1 << 2; // raw-reg: the driver's own event bits, not register bits
pub(crate) const EV_CTRT: u16 = 1 << 3; // raw-reg: the driver's own event bits, not register bits
pub(crate) const EV_VALID: u16 = 1 << 4; // raw-reg: the driver's own event bits, not register bits
/// Device-state changes seen at a DVST, latched apart so a later DVST can't hide them: a bus
/// reset (DVSQ 001) and a suspend (DVSQ 1xx).
const EV_RESET: u16 = 1 << 8; // raw-reg: the driver's own event bits, not register bits
const EV_SUSPEND: u16 = 1 << 9; // raw-reg: the driver's own event bits, not register bits
/// Polls before a FIFO or pipe wait counts as stuck.
const POLLS: u32 = 1_000_000;

/// INTSTS0 as read (36.2.16 / 37.2.18).
#[derive(Clone, Copy)]
pub struct Sts0 {
    pub ctsq: u8,
    pub valid: bool,
    pub dvsq: u8,
    pub vbsts: bool,
    pub brdy: bool,
    pub bemp: bool,
    pub ctrt: bool,
    pub dvst: bool,
    pub resm: bool,
    pub vbint: bool,
}

impl Sts0 {
    /// The latched events (`EV_*`) it shows.
    pub(crate) fn events(&self) -> u16 {
        (self.vbint as u16 * EV_VBINT)
            | (self.resm as u16 * EV_RESM)
            | (self.dvst as u16 * EV_DVST)
            | (self.ctrt as u16 * EV_CTRT)
            | (self.valid as u16 * EV_VALID)
    }
}

/// A pipe's (or the DCP's) control register as read: PID, PBUSY, BSTS (36.2.35–36).
#[derive(Clone, Copy)]
pub struct Ctr {
    pub pid: u8,
    pub pbusy: bool,
    pub bsts: bool,
}

/// The register operations the driver needs, written once over a PAC module (`usbfs`, `usbhs`;
/// ra-data gives them the same shape) and expanded in each instance's `impl sealed::Instance`.
/// `$mbw` is CFIFOSEL.MBW for the FIFO width used.
macro_rules! common_ops {
    ($inst:ident, $m:ident, $mbw:expr) => {
        fn sts0() -> $crate::usb::driver::Sts0 {
            let v = $crate::pac::$inst.intsts0().read();
            $crate::usb::driver::Sts0 {
                ctsq: v.ctsq(),
                valid: v.valid(),
                dvsq: v.dvsq(),
                vbsts: v.vbsts(),
                brdy: v.brdy(),
                bemp: v.bemp(),
                ctrt: v.ctrt(),
                dvst: v.dvst(),
                resm: v.resm(),
                vbint: v.vbint(),
            }
        }

        fn clear_sts0(ev: u16) {
            use $crate::usb::driver::*;
            // Write 0 to clear, 1 to the other flags (36.2.16 note 1).
            $crate::pac::$inst.intsts0().write(|w| {
                w.set_vbint(ev & EV_VBINT == 0);
                w.set_resm(ev & EV_RESM == 0);
                w.set_sofr(true);
                w.set_dvst(ev & EV_DVST == 0);
                w.set_ctrt(ev & EV_CTRT == 0);
                w.set_valid(ev & EV_VALID == 0);
            });
        }

        fn take_brdy() -> u16 {
            let r = $crate::pac::$inst;
            let b = r.brdysts().read().pipebrdy() & r.brdyenb().read().pipebrdye();
            if b != 0 {
                r.brdysts().write(|w| w.set_pipebrdy(!b & 0x3FF));
            }
            b
        }

        fn take_bemp() -> u16 {
            let r = $crate::pac::$inst;
            let b = r.bempsts().read().pipebemp() & r.bempenb().read().pipebempe();
            if b != 0 {
                r.bempsts().write(|w| w.set_pipebemp(!b & 0x3FF));
            }
            b
        }

        fn set_pipe_irqs(mask: u16, on: bool) {
            let r = $crate::pac::$inst;
            r.brdyenb().modify(|w| {
                w.set_pipebrdye(if on {
                    w.pipebrdye() | mask
                } else {
                    w.pipebrdye() & !mask
                })
            });
            r.bempenb().modify(|w| {
                w.set_pipebempe(if on {
                    w.pipebempe() | mask
                } else {
                    w.pipebempe() & !mask
                })
            });
        }

        fn irq_init() {
            let r = $crate::pac::$inst;
            // Stale flags cleared: 0 written only to flags that read 1 (36.2.16 note 3). INTSTS1 is
            // host-mode only and stays masked.
            let stale = Self::sts0().events();
            if stale != 0 {
                Self::clear_sts0(stale);
            }
            r.intenb1().write(|_| {});
            r.nrdyenb().write(|_| {});
            r.brdyenb().write(|w| w.set_pipebrdye(1));
            r.bempenb().write(|w| w.set_pipebempe(1));
            r.dcpcfg().write(|_| {});
            Self::set_dcp_mps(Self::state().ep0_mps.load(core::sync::atomic::Ordering::Relaxed));
            r.intenb0().write(|w| {
                w.set_brdye(true);
                w.set_bempe(true);
                w.set_ctre(true);
                w.set_dvse(true);
                w.set_rsme(true);
                w.set_vbse(true);
            });
        }

        fn set_device_mode() {
            $crate::pac::$inst.syscfg().modify(|w| {
                w.set_dcfm(false);
                w.set_drpd(false);
                w.set_dprpu(false);
            });
        }

        fn set_usbe(on: bool) {
            $crate::pac::$inst.syscfg().modify(|w| w.set_usbe(on));
        }

        fn set_dprpu(on: bool) {
            $crate::pac::$inst.syscfg().modify(|w| w.set_dprpu(on));
        }

        fn wakeup() {
            $crate::pac::$inst.dvstctr0().modify(|w| w.set_wkup(true));
        }

        fn select_fifo(pipe: u8, isel: bool) {
            $crate::pac::$inst.cfifosel().write(|w| {
                w.set_curpipe(pipe);
                w.set_isel(isel);
                w.set_mbw($mbw);
            });
        }

        fn fifo_selected(pipe: u8, isel: bool) -> bool {
            let v = $crate::pac::$inst.cfifosel().read();
            v.curpipe() == pipe && v.isel() == isel
        }

        fn fifo_ready() -> bool {
            $crate::pac::$inst.cfifoctr().read().frdy()
        }

        fn fifo_len() -> usize {
            $crate::pac::$inst.cfifoctr().read().dtln() as usize
        }

        fn fifo_bclr() {
            $crate::pac::$inst.cfifoctr().write(|w| w.set_bclr(true));
        }

        fn fifo_bval() {
            $crate::pac::$inst.cfifoctr().write(|w| w.set_bval(true));
        }

        fn set_dcp_mps(mps: u16) {
            // A new MXPS takes effect with the buffer cleared (36.2.29 note 1); the DCP is at
            // PID = NAK whenever this runs (start-up, bus reset).
            $crate::pac::$inst.dcpmaxp().write(|w| w.set_mxps(mps as u8));
            Self::select_fifo(0, false);
            while !Self::fifo_selected(0, false) {}
            Self::fifo_bclr();
        }

        fn deselect(pipe: u8) {
            if $crate::pac::$inst.cfifosel().read().curpipe() == pipe {
                Self::select_fifo(0, false);
            }
        }

        fn request() -> [u8; 8] {
            let r = $crate::pac::$inst;
            let q = r.usbreq().read();
            let v = r.usbval().read().wvalue().to_le_bytes();
            let i = r.usbindx().read().windex().to_le_bytes();
            let l = r.usbleng().read().wlentuh().to_le_bytes();
            [
                q.bmrequesttype(),
                q.brequest(),
                v[0],
                v[1],
                i[0],
                i[1],
                l[0],
                l[1],
            ]
        }

        fn ctr(n: u8) -> $crate::usb::driver::Ctr {
            let r = $crate::pac::$inst;
            if n == 0 {
                let v = r.dcpctr().read();
                $crate::usb::driver::Ctr {
                    pid: v.pid(),
                    pbusy: v.pbusy(),
                    bsts: v.bsts(),
                }
            } else {
                let v = r.pipectr(n as usize - 1).read();
                $crate::usb::driver::Ctr {
                    pid: v.pid(),
                    pbusy: v.pbusy(),
                    bsts: v.bsts(),
                }
            }
        }

        fn write_pid(n: u8, pid: u8) {
            let r = $crate::pac::$inst;
            if n == 0 {
                r.dcpctr().modify(|w| {
                    w.set_pid(pid);
                    w.set_ccpl(false);
                    w.set_sqclr(false);
                    w.set_sqset(false);
                });
            } else {
                r.pipectr(n as usize - 1).modify(|w| {
                    w.set_pid(pid);
                    w.set_sqclr(false);
                    w.set_sqset(false);
                    w.set_aclrm(false);
                });
            }
        }

        fn set_ccpl() {
            $crate::pac::$inst.dcpctr().modify(|w| {
                w.set_ccpl(true);
                w.set_sqclr(false);
                w.set_sqset(false);
            });
        }

        fn sqclr(n: u8) {
            $crate::pac::$inst.pipectr(n as usize - 1).modify(|w| {
                w.set_sqclr(true);
                w.set_sqset(false);
                w.set_aclrm(false);
            });
        }

        fn aclrm(n: u8, on: bool) {
            $crate::pac::$inst.pipectr(n as usize - 1).modify(|w| {
                w.set_aclrm(on);
                w.set_sqclr(false);
                w.set_sqset(false);
            });
        }

        fn pipe_config(plan: &$crate::usb::pipes::PipePlan) {
            let r = $crate::pac::$inst;
            let ty: u8 = match plan.ep_type {
                embassy_usb_driver::EndpointType::Bulk => 0b01,
                embassy_usb_driver::EndpointType::Interrupt => 0b10,
                embassy_usb_driver::EndpointType::Isochronous => 0b11,
                embassy_usb_driver::EndpointType::Control => 0,
            };
            r.pipesel().write(|w| w.set_pipesel(plan.pipe));
            r.pipecfg().write(|w| {
                w.set_type_(ty);
                w.set_dblb(plan.dblb);
                w.set_dir(plan.dir_in);
                w.set_epnum(plan.epnum);
            });
            Self::pipe_buffer(plan);
            r.pipemaxp().write(|w| w.set_mxps(plan.mps));
            // Isochronous: the (micro)frame interval; IFIS = 0 (an IN packet the host didn't
            // take stays queued).
            r.pipeperi().write(|w| w.set_iitv(plan.iitv));
            r.pipesel().write(|w| w.set_pipesel(0));
        }

        fn usbaddr() -> u8 {
            $crate::pac::$inst.usbaddr().read().usbaddr()
        }
    };
}
pub(crate) use common_ops;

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
    /// Bus resets seen (wrapping), so the control pipe can tell a stage from before one.
    resets: AtomicU8,
    /// Endpoint 0's packet size, from `Driver::start`.
    pub(crate) ep0_mps: AtomicU16,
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
            resets: AtomicU8::new(0),
            ep0_mps: AtomicU16::new(64),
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
        let s = T::state();
        let sts0 = T::sts0();
        if sts0.brdy {
            let b = T::take_brdy();
            s.brdy.fetch_or(b, Ordering::AcqRel);
            wake_pipes(s, b);
        }
        if sts0.bemp {
            let b = T::take_bemp();
            s.bemp.fetch_or(b, Ordering::AcqRel);
            wake_pipes(s, b);
        }
        let clear = latch(s, &sts0);
        if clear != 0 {
            T::clear_sts0(clear);
        }
        // One read back before the ICU flag is cleared (14.4: the source must have negated).
        let _ = T::sts0();
        icu::clear(I::IRQ);
        // Anything that came in between the read and the clear: on USBFS's edge output it would
        // otherwise wait for the next event; handled by going round again (re-entering pends it).
        let again = T::sts0();
        if again.brdy || again.bemp || again.events() & !EV_VALID != 0 {
            cortex_m::peripheral::NVIC::pend(I::IRQ);
        }
    }
}

/// Latch INTSTS0's events into `s` and wake whoever waits for them; returns the events to clear.
/// VALID is latched but left set: `Bus::poll` clears it once it has read the request,
/// so until then the hardware refuses DCP PID = BUF (36.2.30 PID note) and a stage still running
/// for an abandoned request can't send.
fn latch(s: &State, sts0: &Sts0) -> u16 {
    let ev = sts0.events();
    if ev != 0 {
        let mut latched = ev;
        if sts0.dvst {
            s.dvsq.store(sts0.dvsq, Ordering::Release);
            if sts0.dvsq == 0b001 {
                latched |= EV_RESET;
                s.resets.fetch_add(1, Ordering::AcqRel);
            } else if sts0.dvsq & 0b100 != 0 {
                latched |= EV_SUSPEND;
            }
        }
        if sts0.ctrt {
            s.ctsq.store(sts0.ctsq, Ordering::Release);
        }
        s.events.fetch_or(latched, Ordering::AcqRel);
        // Both wakers for any event: `Bus::poll` reports SETUPs too, and a control stage in
        // progress returns at once on a bus event (the stack doesn't poll meanwhile).
        s.bus_waker.wake();
        s.ep0_waker.wake();
    }
    ev & !EV_VALID
}

/// A bus state change the latched events show, for `Bus::poll`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BusChange {
    /// VBUS changed (VBINT): the caller reads VBSTS.
    Vbus,
    Reset,
    Suspend,
    Resume,
}

/// Take the next latched bus change from `s`, if any.
fn next_bus_change(s: &State) -> Option<BusChange> {
    // One change per call, in the order they matter; DVST itself only wakes the task.
    s.take(EV_DVST);
    [
        (EV_VBINT, BusChange::Vbus),
        (EV_RESET, BusChange::Reset),
        (EV_SUSPEND, BusChange::Suspend),
        (EV_RESM, BusChange::Resume),
    ]
    .into_iter()
    .find(|&(bit, _)| s.take(bit) != 0)
    .map(|(_, c)| c)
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
    pins: Option<[PeripheralPin<'d>; 2]>,
    _p: PhantomData<&'d T>,
}

impl<'d, T: Instance> Driver<'d, T> {
    pub(crate) fn new_inner<I: Interrupt>(
        _peri: Peri<'d, T>,
        _irq: impl Binding<I, InterruptHandler<T>> + 'd,
        vbus: Option<PeripheralPin<'d>>,
        pins: Option<[PeripheralPin<'d>; 2]>,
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

    fn alloc(&mut self, dir: Direction, config: &EndpointConfig) -> Result<Endpoint<'d, T>, EndpointAllocError> {
        // No high-bandwidth (several transactions per microframe) pipes.
        if config.additional_transactions != 0 {
            return Err(EndpointAllocError);
        }
        let plan = self.alloc.alloc(
            config.ep_type,
            dir == Direction::In,
            config.addr.map(|a| a.index() as u8),
            config.max_packet_size,
            config.interval,
            self.cap,
        )?;
        self.plans[plan.pipe as usize] = Some(plan);
        let info = EndpointInfo::new(
            EndpointAddress::from_parts(plan.epnum as usize, dir),
            config.ep_type,
            config.max_packet_size,
            config.interval,
        );
        Ok(Endpoint {
            plan,
            info,
            _p: PhantomData,
        })
    }
}

/// An endpoint of controller `T` (either direction: `info().addr` says which).
pub struct Endpoint<'d, T: Instance> {
    plan: PipePlan,
    info: EndpointInfo,
    _p: PhantomData<&'d T>,
}

impl<'d, T: Instance> embassy_usb_driver::Driver<'d> for Driver<'d, T> {
    type EndpointOut = Endpoint<'d, T>;
    type EndpointIn = Endpoint<'d, T>;
    type Bus = Bus<'d, T>;

    fn alloc_endpoint_out(&mut self, config: &EndpointConfig) -> Result<Self::EndpointOut, EndpointAllocError> {
        self.alloc(Direction::Out, config)
    }

    fn alloc_endpoint_in(&mut self, config: &EndpointConfig) -> Result<Self::EndpointIn, EndpointAllocError> {
        self.alloc(Direction::In, config)
    }

    fn start(self, control_max_packet_size: u16) -> Self::Bus {
        assert!(
            valid_ep0_mps(control_max_packet_size),
            "embassy-ra: USB endpoint 0 packet size must be 8, 16, 32 or 64"
        );
        T::state().ep0_mps.store(control_max_packet_size, Ordering::Relaxed);
        Bus {
            plans: self.plans,
            cap: self.cap,
            vbus: self.vbus,
            _pins: self.pins,
            power_reported: false,
            mps: control_max_packet_size,
            _p: PhantomData,
        }
    }
}

/// The bus side of the driver, the control pipe (the DCP, 36.3.9) included.
pub struct Bus<'d, T: Instance> {
    plans: [Option<PipePlan>; 10],
    cap: Speed,
    vbus: Option<PeripheralPin<'d>>,
    _pins: Option<[PeripheralPin<'d>; 2]>,
    power_reported: bool,
    /// Endpoint 0's packet size.
    mps: u16,
    _p: PhantomData<&'d T>,
}

// CTSQ stages (36.2.16): 001 read data, 010 read status, 011 write data, 100 write status,
// 101 no-data status, 110 sequence error, 000 idle / end.
const CTSQ_NODATA: u8 = 0b101;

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
        T::irq_init();
    }

    fn vbus_present(&self) -> bool {
        if self.vbus.is_none() {
            return true;
        }
        // VBSTS read equal three times (36.2.16 VBINT).
        loop {
            let a = T::sts0().vbsts;
            if T::sts0().vbsts == a && T::sts0().vbsts == a {
                return a;
            }
        }
    }

    /// Whether the control request in progress can no longer complete: the bus is down, or a
    /// reset, suspend, VBUS change or new SETUP is waiting for `poll` (left for it to report).
    fn control_aborted(&self) -> bool {
        let s = T::state();
        let vbus = if self.vbus.is_some() { EV_VBINT } else { 0 };
        !s.running.load(Ordering::Acquire)
            || s.events.load(Ordering::Acquire) & (EV_VALID | EV_RESET | EV_SUSPEND | vbus) != 0
    }

    /// Wait for one of the DCP's buffer events (`bemp` for IN, else BRDY), or the request's
    /// abort.
    async fn wait_dcp(&self, bemp: bool) -> Result<(), EndpointDisabledError> {
        let s = T::state();
        poll_fn(|cx| {
            s.ep0_waker.register(cx.waker());
            if self.control_aborted() {
                return Poll::Ready(Err(EndpointDisabledError));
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

    /// Send one packet of the DCP's IN data stage and wait until the host has it.
    async fn dcp_in_packet(&self, data: &[u8]) -> Result<(), EndpointDisabledError> {
        write_packet::<T>(0, true, data, self.mps as usize);
        set_pid::<T>(0, Pid::Buf);
        self.wait_dcp(true).await
    }

    /// Finish the status stage: PID = BUF with CCPL = 1 (36.3.9.2).
    fn complete(&self) {
        set_pid::<T>(0, Pid::Buf);
        T::set_ccpl();
    }

    /// The SETUP waiting, if any: the request (36.2.24–27), read from the registers, not the FIFO;
    /// then VALID cleared (which lets PID = BUF be set again) and whatever an abandoned stage left
    /// in the DCP's buffer dropped (BCLR, allowed at PID = NAK, which the SETUP set: 36.3.9.2(1)).
    fn take_setup(&self) -> Option<[u8; 8]> {
        let s = T::state();
        if s.events.load(Ordering::Acquire) & EV_VALID == 0 {
            return None;
        }
        let req = cortex_m::interrupt::free(|_| {
            let req = T::request();
            T::clear_sts0(EV_VALID);
            s.take(EV_VALID);
            req
        });
        select_checked::<T>(0, true);
        T::fifo_bclr();
        s.brdy.fetch_and(!1, Ordering::AcqRel);
        s.bemp.fetch_and(!1, Ordering::AcqRel);
        trace!("usb: setup {:x}, ctsq {}", req, s.ctsq.load(Ordering::Relaxed));
        Some(req)
    }
}

impl<'d, T: Instance> embassy_usb_driver::Bus for Bus<'d, T> {
    async fn enable(&mut self) {
        self.power_up();
        T::attach();
    }

    async fn disable(&mut self) {
        let s = T::state();
        if s.running.swap(false, Ordering::AcqRel) {
            T::set_dprpu(false);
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
            while let Some(change) = next_bus_change(s) {
                match change {
                    BusChange::Vbus => {
                        if self.vbus.is_some() && !self.vbus_present() {
                            self.power_reported = false;
                            return Poll::Ready(Event::PowerRemoved);
                        }
                    }
                    BusChange::Reset => {
                        // Bus reset: hardware NAKed every pipe and cleared the address (36.3.3.4).
                        s.enabled.store(0, Ordering::Release);
                        for w in &s.pipe_wakers {
                            w.wake();
                        }
                        // DCPMAXP back to the stack's endpoint-0 size; isochronous intervals in
                        // the negotiated speed's (micro)frames.
                        T::set_dcp_mps(s.ep0_mps.load(Ordering::Relaxed));
                        let speed = T::speed();
                        for p in self.plans.iter_mut().flatten() {
                            *p = p.at_speed(speed);
                        }
                        return Poll::Ready(Event::Reset(match speed {
                            Speed::Full => embassy_usb_driver::Speed::Full,
                            Speed::High => embassy_usb_driver::Speed::High,
                        }));
                    }
                    BusChange::Suspend => return Poll::Ready(Event::Suspend),
                    BusChange::Resume => return Poll::Ready(Event::Resume),
                }
            }
            match self.take_setup() {
                Some(req) => Poll::Ready(Event::Setup(req)),
                None => Poll::Pending,
            }
        })
        .await
    }

    fn control_max_packet_size(&self) -> usize {
        self.mps as usize
    }

    async fn control_data_out(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        let mps = self.mps as usize;
        // Receive direction (read back, 36.2.6), then let the host send.
        select_checked::<T>(0, false);
        set_pid::<T>(0, Pid::Buf);
        let mut got = 0;
        loop {
            self.wait_dcp(false).await.map_err(|_| EndpointError::Disabled)?;
            let n = read_packet::<T>(0, &mut buf[got..])?;
            got += n;
            if n < mps || got == buf.len() {
                return Ok(got);
            }
        }
    }

    async fn control_data_in(&mut self, data: &[u8], needs_zlp: bool) -> Result<(), EndpointDisabledError> {
        let mps = self.mps as usize;
        if data.is_empty() && T::state().ctsq.load(Ordering::Acquire) == CTSQ_NODATA {
            // No data stage (wLength 0): just the status stage.
            self.complete();
            return Ok(());
        }
        for chunk in data.chunks(mps) {
            self.dcp_in_packet(chunk).await?;
        }
        // An empty response to a request with a data stage is one empty packet.
        if data.is_empty() || (needs_zlp && data.len() % mps == 0) {
            self.dcp_in_packet(&[]).await?;
        }
        // The host's status stage (a zero-length OUT) is ACKed once CCPL is set.
        self.complete();
        Ok(())
    }

    async fn control_accept(&mut self) {
        if !self.control_aborted() {
            self.complete();
        }
    }

    async fn control_reject(&mut self) {
        set_pid::<T>(0, Pid::Stall);
    }

    async fn control_accept_set_address(&mut self, addr: u8) {
        // SET_ADDRESS is answered by the hardware (36.3.9.2(4)), which still raises VALID, so the
        // stack sees the request (checked on the EK-RA8M2); USBADDR holds the result.
        let _ = (addr, T::usbaddr());
    }

    async fn endpoint_set_enabled(&mut self, ep: EndpointAddress, enabled: bool) {
        let Some(plan) = self.pipe_of(ep) else { return };
        let s = T::state();
        let n = plan.pipe;
        set_pid::<T>(n, Pid::Nak);
        if enabled {
            configure_pipe::<T>(&plan);
            T::set_pipe_irqs(1 << n, true);
            set_pid::<T>(n, Pid::Buf);
            s.enabled.fetch_or(1 << n, Ordering::AcqRel);
        } else {
            s.enabled.fetch_and(!(1 << n), Ordering::AcqRel);
        }
        s.pipe_wakers[n as usize].wake();
    }

    fn endpoint_is_enabled(&mut self, ep: EndpointAddress) -> bool {
        if ep.index() == 0 {
            return true;
        }
        self.pipe_of(ep).is_some_and(|p| pipe_enabled::<T>(p.pipe))
    }

    async fn endpoint_set_stalled(&mut self, ep: EndpointAddress, stalled: bool) {
        if ep.index() == 0 {
            set_pid::<T>(0, if stalled { Pid::Stall } else { Pid::Nak });
            return;
        }
        if let Some(plan) = self.pipe_of(ep) {
            set_stall::<T>(&plan, stalled);
        }
    }

    fn endpoint_is_stalled(&mut self, ep: EndpointAddress) -> bool {
        match self.pipe_of(ep) {
            Some(p) if ep.index() != 0 => is_stalled::<T>(&p),
            _ => T::ctr(0).pid & 0b10 != 0,
        }
    }

    async fn remote_wakeup(&mut self) -> Result<(), Unsupported> {
        if T::state().dvsq.load(Ordering::Acquire) & 0b100 == 0 {
            return Err(Unsupported);
        }
        T::wakeup();
        Ok(())
    }
}

fn pipe_enabled<T: Instance>(n: u8) -> bool {
    T::state().enabled.load(Ordering::Acquire) & (1 << n) != 0
}

/// Set or clear a STALL on a bulk or interrupt pipe (isochronous pipes have no halt). Clearing
/// goes back to NAK, DATA0 (SQCLR), then running again if enabled (36.3.4.7).
fn set_stall<T: Instance>(plan: &PipePlan, stalled: bool) {
    if plan.ep_type == EndpointType::Isochronous {
        return;
    }
    let n = plan.pipe;
    if stalled {
        set_pid::<T>(n, Pid::Stall);
    } else {
        set_pid::<T>(n, Pid::Nak);
        T::sqclr(n);
        if pipe_enabled::<T>(n) {
            set_pid::<T>(n, Pid::Buf);
        }
    }
    T::state().pipe_wakers[n as usize].wake();
}

fn is_stalled<T: Instance>(plan: &PipePlan) -> bool {
    plan.ep_type != EndpointType::Isochronous && T::ctr(plan.pipe).pid & 0b10 != 0
}

/// The PID as the `Pid` steps know it.
fn pid_of(v: u8) -> Pid {
    match v {
        0 => Pid::Nak,
        1 => Pid::Buf,
        _ => Pid::Stall,
    }
}

/// Move pipe `n`'s (0: the DCP's) PID to `to` by the allowed steps (36.2.35), waiting for
/// PBUSY = 0 after a software BUF → NAK.
fn set_pid<T: Instance>(n: u8, to: Pid) {
    let from = pid_of(T::ctr(n).pid);
    for &v in pid_writes(from, to) {
        T::write_pid(n, v as u8);
    }
    if n != 0 && from == Pid::Buf && to == Pid::Nak {
        spin("pipe idle", || !T::ctr(n).pbusy);
    }
}

/// Configure pipe `plan.pipe` (36.3.4.1): with PID = NAK and the pipe in no CURPIPE, PIPESEL then
/// PIPECFG / PIPEBUF / PIPEMAXP / PIPEPERI; ACLRM 1 → 0 clears its buffers; SQCLR starts DATA0.
fn configure_pipe<T: Instance>(plan: &PipePlan) {
    let n = plan.pipe;
    // One critical section: CURPIPE must stay off the pipe, and PIPESEL on it, throughout
    // (36.3.4.1), with endpoints possibly driven from an interrupt executor.
    cortex_m::interrupt::free(|_| {
        T::deselect(n);
        T::pipe_config(plan);
        T::aclrm(n, true);
        cortex_m::asm::delay(200); // ≥ 100 ns (36.3.6(1))
        T::aclrm(n, false);
        T::sqclr(n);
    });
    let s = T::state();
    s.brdy.fetch_and(!(1 << n), Ordering::AcqRel);
    s.bemp.fetch_and(!(1 << n), Ordering::AcqRel);
}

/// Select pipe `n` on CFIFO (`isel` for the DCP's direction) at the instance's width, and wait
/// until the port is ready (36.3.7: read CURPIPE back, then FRDY).
fn select_fifo<T: Instance>(n: u8, isel: bool) {
    select_checked::<T>(n, isel);
    spin("FIFO ready", T::fifo_ready);
}

/// Select pipe `n` on CFIFO and read CURPIPE / ISEL back (36.2.6), without waiting for FRDY.
fn select_checked<T: Instance>(n: u8, isel: bool) {
    T::select_fifo(n, isel);
    spin("FIFO select", || T::fifo_selected(n, isel));
}

/// Read the packet waiting in pipe `n` into `buf`: its length, or `BufferOverflow` if it doesn't
/// fit (the packet is dropped either way).
fn read_packet<T: Instance>(n: u8, buf: &mut [u8]) -> Result<usize, EndpointError> {
    cortex_m::interrupt::free(|_| {
        select_fifo::<T>(n, false);
        let len = T::fifo_len();
        if len == 0 || len > buf.len() {
            T::fifo_bclr();
            return if len == 0 {
                Ok(0)
            } else {
                Err(EndpointError::BufferOverflow)
            };
        }
        T::read_fifo(&mut buf[..len]);
        Ok(len)
    })
}

/// Write `data` (at most a packet) into pipe `n`'s buffer; a short packet (or ZLP) is sent with
/// BVAL, a full one goes by itself.
fn write_packet<T: Instance>(n: u8, isel: bool, data: &[u8], mps: usize) {
    cortex_m::interrupt::free(|_| {
        select_fifo::<T>(n, isel);
        if data.is_empty() {
            T::fifo_bval();
            return;
        }
        T::write_fifo(data);
        if data.len() < mps {
            T::fifo_bval();
        }
    })
}

impl<'d, T: Instance> embassy_usb_driver::Endpoint for Endpoint<'d, T> {
    fn info(&self) -> EndpointInfo {
        self.info
    }

    async fn wait_enabled(&mut self) {
        let n = self.plan.pipe;
        let s = T::state();
        poll_fn(|cx| {
            s.pipe_wakers[n as usize].register(cx.waker());
            if pipe_enabled::<T>(n) {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await
    }

    fn is_enabled(&self) -> bool {
        pipe_enabled::<T>(self.plan.pipe)
    }

    async fn set_stalled(&mut self, stalled: bool) {
        set_stall::<T>(&self.plan, stalled);
    }

    fn is_stalled(&self) -> bool {
        is_stalled::<T>(&self.plan)
    }
}

/// Wait until pipe `n`'s buffer is ready (BSTS = 1: data to read, or room to write) or the pipe is
/// disabled.
async fn wait_ready<T: Instance>(n: u8) -> Result<(), EndpointDisabledError> {
    let s = T::state();
    poll_fn(|cx| {
        s.pipe_wakers[n as usize].register(cx.waker());
        if !pipe_enabled::<T>(n) {
            return Poll::Ready(Err(EndpointDisabledError));
        }
        s.brdy.fetch_and(!(1 << n), Ordering::AcqRel);
        if T::ctr(n).bsts {
            Poll::Ready(Ok(()))
        } else {
            Poll::Pending
        }
    })
    .await
}

impl<'d, T: Instance> embassy_usb_driver::EndpointOut for Endpoint<'d, T> {
    async fn read_transfer(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        let n = self.plan.pipe;
        let mps = self.plan.mps as usize;
        let mut got = 0;
        loop {
            wait_ready::<T>(n).await.map_err(|_| EndpointError::Disabled)?;
            let len = read_packet::<T>(n, &mut buf[got..])?;
            got += len;
            if len < mps || got == buf.len() {
                return Ok(got);
            }
        }
    }
}

impl<'d, T: Instance> embassy_usb_driver::EndpointIn for Endpoint<'d, T> {
    async fn write_transfer(&mut self, buf: &[u8], needs_zlp: bool) -> Result<(), EndpointDisabledError> {
        let n = self.plan.pipe;
        let mps = self.plan.mps as usize;
        for chunk in buf.chunks(mps) {
            wait_ready::<T>(n).await?;
            write_packet::<T>(n, false, chunk, mps);
        }
        if buf.is_empty() || (needs_zlp && buf.len() % mps == 0) {
            wait_ready::<T>(n).await?;
            write_packet::<T>(n, false, &[], mps);
        }
        Ok(())
    }
}

/// [`Driver`] construction helpers used by `fs.rs`/`hs.rs`.
pub(crate) fn vbus_pin<'d, T: Instance>(pin: Peri<'d, impl VbusPin<T>>) -> PeripheralPin<'d> {
    let psel = pin.psel();
    PeripheralPin::new(pin, psel, Drive::Low)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dvst(dvsq: u8) -> Sts0 {
        Sts0 {
            ctsq: 0,
            valid: false,
            dvsq,
            vbsts: true,
            brdy: false,
            bemp: false,
            ctrt: false,
            dvst: true,
            resm: false,
            vbint: false,
        }
    }

    #[test]
    fn reset_then_address_before_poll_is_still_a_reset() {
        // A bus reset (DVSQ 001) and the hardware-answered SET_ADDRESS (DVSQ 010) both land
        // before the task polls: the reset must not be lost (it ends pending transfers).
        let s = State::new();
        latch(&s, &dvst(0b001));
        latch(&s, &dvst(0b010));
        assert_eq!(next_bus_change(&s), Some(BusChange::Reset));
        assert_eq!(next_bus_change(&s), None);
    }

    #[test]
    fn suspend_after_reset_reports_both() {
        let s = State::new();
        latch(&s, &dvst(0b001));
        latch(&s, &dvst(0b101));
        assert_eq!(next_bus_change(&s), Some(BusChange::Reset));
        assert_eq!(next_bus_change(&s), Some(BusChange::Suspend));
        assert_eq!(next_bus_change(&s), None);
    }

    #[test]
    fn resume_with_a_state_change_is_not_lost() {
        let s = State::new();
        let mut r = dvst(0b010);
        r.resm = true;
        latch(&s, &r);
        assert_eq!(next_bus_change(&s), Some(BusChange::Resume));
        assert_eq!(next_bus_change(&s), None);
    }
}

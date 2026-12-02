//! I²C bus interface, IIC (User's Manual section 39): IIC0–IIC2 as masters.
//!
//! The bit rate comes from PCLKB (IICφ = PCLKB / 2^CKS, 39.2.3) with the SCL synchronous circuit
//! and a one-stage digital noise filter on; it is computed as if SCL rose and fell instantly, so the
//! real rate (slowed by the bus's rise and fall times) is never above the requested one. A NACK, a
//! lost arbitration and a stuck bus (the hardware timeout, 39.12.1) end a transfer with an error
//! and a stop condition; the module is reset if the bus doesn't free.
//!
//! Pins: `SCLn_x` / `SDAn_x` at PSEL 00111b (20.6). The SCI's simple-I²C functions share those
//! names at other PSEL values and are not IIC pins.

use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::Poll;

use embassy_hal_internal::Peri;
use embassy_hal_internal::drop::OnDrop;
use embassy_sync::waitqueue::AtomicWaker;
use embedded_hal_1::i2c::Operation;

use crate::claim::Resource;
use crate::gpio::{Drive, GroupMismatch, PeripheralPin, check_groups};
use crate::icu::{self, Event};
use crate::interrupt::typelevel::{Binding, Handler, Interrupt};
use crate::mode::{Async, Blocking, Mode as DriverMode};
use crate::pac;
use crate::time::Hertz;

/// An I²C error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The address or a data byte was not acknowledged.
    Nack(NackSource),
    /// SCL was stuck (the hardware timeout, 39.12.1).
    Timeout,
    /// The bus stayed busy (another master, or SDA/SCL held low) before a start condition.
    BusBusy,
    /// Another master won the bus (39.10.1).
    ArbitrationLost,
    /// A read of no bytes: a master receive clocks at least one byte (39.3.4).
    ZeroLengthRead,
}

/// What a NACK answered.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum NackSource {
    Address,
    Data,
}

impl embedded_hal_1::i2c::Error for Error {
    fn kind(&self) -> embedded_hal_1::i2c::ErrorKind {
        use embedded_hal_1::i2c::{ErrorKind, NoAcknowledgeSource};
        match self {
            Error::Nack(NackSource::Address) => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address),
            Error::Nack(NackSource::Data) => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Data),
            Error::Timeout | Error::BusBusy => ErrorKind::Bus,
            Error::ArbitrationLost => ErrorKind::ArbitrationLoss,
            Error::ZeroLengthRead => ErrorKind::Other,
        }
    }
}

/// I²C master configuration.
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub struct Config {
    /// The fastest bus speed wanted: the driver takes the fastest rate at or below it that meets
    /// its mode's SCL timing ([`I2c::frequency`] reports it). At most 1 MHz on the `_A` pins and
    /// 400 kHz on the others (Fast-mode Plus is `_A`-only, 39.2.6); at least the slowest setting
    /// (PCLKB / 128 / 68, about 7.2 kHz under `pll_1ghz`).
    ///
    /// The hardware timeout that ends a transfer on a stuck bus is 65 536 / IICφ: about 33.6 ms at
    /// 100 kHz, 8.4 ms at 400 kHz and 2.1 ms at 1 MHz under `pll_1ghz`. It counts any SCL low
    /// time, a device's clock stretching included, and, in async mode, the time the IIC holds SCL
    /// while the executor is busy elsewhere: transfers that stretch (or wait) longer than that
    /// end with `Error::Timeout`.
    pub frequency: Hertz,
    /// Turn on the pins' internal pull-ups (weak: for short buses and tests; real buses want
    /// external pull-ups).
    pub pullup: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            frequency: Hertz::khz(100),
            pullup: false,
        }
    }
}

// ICCR1 (39.2.1).
const ICCR1_IICRST: u8 = 1 << 6;
const ICCR1_ICE: u8 = 1 << 7;
// ICCR2 (39.2.2).
const ICCR2_ST: u8 = 1 << 1;
const ICCR2_RS: u8 = 1 << 2;
const ICCR2_SP: u8 = 1 << 3;
const ICCR2_TRS: u8 = 1 << 5;
const ICCR2_MST: u8 = 1 << 6;
const ICCR2_BBSY: u8 = 1 << 7;
// ICMR1 (39.2.3): CKS 6:4; BCWP (bit 3) = 1 leaves BC alone.
const ICMR1_BCWP: u8 = 1 << 3;
// ICMR2 (39.2.4): count SCL low and high for the timeout, long mode.
const ICMR2_TMOL: u8 = 1 << 1;
const ICMR2_TMOH: u8 = 1 << 2;
// ICMR3 (39.2.5).
const ICMR3_ACKBT: u8 = 1 << 3;
const ICMR3_ACKWP: u8 = 1 << 4;
const ICMR3_WAIT: u8 = 1 << 6;
// ICFER (39.2.6).
const ICFER_TMOE: u8 = 1 << 0;
const ICFER_MALE: u8 = 1 << 1;
const ICFER_NACKE: u8 = 1 << 4;
const ICFER_NFE: u8 = 1 << 5;
const ICFER_SCLE: u8 = 1 << 6;
const ICFER_FMPE: u8 = 1 << 7;
// ICSR2 (39.2.10); TMOF to TEND clear by writing 0.
pub(crate) const ICSR2_TMOF: u8 = 1 << 0;
pub(crate) const ICSR2_AL: u8 = 1 << 1;
const ICSR2_START: u8 = 1 << 2;
const ICSR2_STOP: u8 = 1 << 3;
pub(crate) const ICSR2_NACKF: u8 = 1 << 4;
const ICSR2_RDRF: u8 = 1 << 5;
const ICSR2_TEND: u8 = 1 << 6;
const ICSR2_TDRE: u8 = 1 << 7;
/// ICBRL/ICBRH bits 7:5 are written 1 (39.2.15, 39.2.16).
const ICBR_ONES: u8 = 0b111 << 5;
/// PSEL for the IIC functions (20.6).
#[allow(dead_code)]
const PSEL_IIC: u8 = 0b00111;
/// Polls before a wait is declared stuck even though the hardware timeout should have ended it.
const POLLS: u32 = 50_000_000;

/// The error, if any, an ICSR2 value shows: the timeout first, then a lost arbitration, then a
/// NACK (of the address if `address_phase`).
pub(crate) fn classify(icsr2: u8, address_phase: bool) -> Option<Error> {
    if icsr2 & ICSR2_TMOF != 0 {
        Some(Error::Timeout)
    } else if icsr2 & ICSR2_AL != 0 {
        Some(Error::ArbitrationLost)
    } else if icsr2 & ICSR2_NACKF != 0 {
        Some(Error::Nack(if address_phase {
            NackSource::Address
        } else {
            NackSource::Data
        }))
    } else {
        None
    }
}

/// A bit rate setting: ICMR1.CKS, ICBRH.BRH, ICBRL.BRL, and the rate they give (with tr = tf = 0).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct BitRate {
    pub cks: u8,
    pub brh: u8,
    pub brl: u8,
    pub actual: Hertz,
    /// Fast-mode Plus (above 400 kHz): ICFER.FMPE.
    pub fast_plus: bool,
}

/// The fastest rate the pins allow: Fast-mode Plus (1 MHz) only on the `_A` pins (39.2.6 note 1),
/// 400 kHz otherwise.
pub(crate) fn max_rate(group: Option<char>) -> Hertz {
    if group == Some('A') {
        Hertz::mhz(1)
    } else {
        Hertz::khz(400)
    }
}

/// SCL low and high minimums in ns per mode (I²C-bus specification UM10204, which 39.2.16 refers
/// to): Standard (≤ 100 kHz), Fast (≤ 400 kHz), Fast-mode Plus (≤ 1 MHz).
fn scl_minimums(rate: u32) -> (u64, u64) {
    match rate {
        0..=100_000 => (4_700, 4_000),
        100_001..=400_000 => (1_300, 600),
        _ => (500, 260),
    }
}

/// The fastest setting at or below `want` (clamped to 1 MHz) whose SCL low and high times meet the
/// mode's minimums, with SCLE = 1, NFE = 1 and one filter stage: SCL low = (BRL + c) / IICφ and high
/// = (BRH + c) / IICφ, c = 4 for CKS = 0 and 3 otherwise (39.2.16 formulas (3), (5)); BRL and BRH
/// both above the one filter stage (39.2.15, 39.2.16). Of the CKS values giving the same rate, the
/// largest: the hardware timeout is 65 536 IICφ cycles (39.12.1), so the longest wins. A `want`
/// below the slowest setting (CKS 7, BRL = BRH = 31; about 7.2 kHz from PCLKB 62.5 MHz) gets the
/// slowest.
pub(crate) fn bit_rate(pclkb: Hertz, want: Hertz) -> BitRate {
    let want = want.0.clamp(1, 1_000_000);
    let (min_low, min_high) = scl_minimums(want);
    let mut best: Option<BitRate> = None;
    for cks in 0..8u8 {
        let f = (pclkb.0 >> cks) as u64;
        let c = if cks == 0 { 4 } else { 3 };
        let counts = |ns: u64| (ns * f).div_ceil(1_000_000_000);
        // The shortest period for `want`, split in the minimums' proportion, each half at least
        // its minimum.
        let total = (f).div_ceil(want as u64);
        let mut low = counts(min_low).max((total * min_low).div_ceil(min_low + min_high));
        let mut high = counts(min_high).max(2 + c);
        if low + high < total {
            high = total - low;
        }
        low = low.max(2 + c);
        let (brl, brh) = (low - c, high - c);
        if brl > 31 || brh > 31 || brh < 2 {
            continue;
        }
        let actual = Hertz((f / (low + high)) as u32);
        if actual.0 <= want && best.is_none_or(|b| actual.0 >= b.actual.0) {
            best = Some(BitRate {
                cks,
                brh: brh as u8,
                brl: brl as u8,
                actual,
                fast_plus: want > 400_000,
            });
        }
    }
    best.unwrap_or(BitRate {
        cks: 7,
        brh: 31,
        brl: 31,
        actual: Hertz(((pclkb.0 >> 7) as u64 / (31 + 3) / 2) as u32),
        fast_plus: false,
    })
}

/// [`crate::gpio::check_groups`], for the hardware tests.
#[cfg(feature = "_test")]
#[doc(hidden)]
pub fn __test_check_groups(pins: &[(&'static str, Option<char>)]) -> Result<(), crate::gpio::GroupMismatch> {
    crate::gpio::check_groups(pins)
}

pub(crate) mod sealed {
    pub trait Instance {
        /// 0, 1 or 2.
        const INDEX: usize;
        fn regs() -> crate::pac::iic::Iic;
    }
}

/// The wakers of IIC0–IIC2's async transfers.
pub(crate) static WAKERS: [AtomicWaker; 3] = [const { AtomicWaker::new() }; 3];

/// An IIC channel: `IIC0`, `IIC1` or `IIC2`.
#[allow(private_bounds)]
pub trait Instance: sealed::Instance + embassy_hal_internal::PeripheralType + 'static {
    /// The module-stop bit (MSTPCRB).
    const MODULE: crate::shared::Module;
    /// The claim table's index for the channel.
    const CLAIM: u16;
    /// IICn_RXI, IICn_TXI, IICn_TEI, IICn_EEI (Table 14.5).
    const RXI: Event;
    const TXI: Event;
    const TEI: Event;
    const EEI: Event;
}

macro_rules! instance {
    ($name:ident, $index:expr, $module:ident, $event:expr) => {
        impl sealed::Instance for crate::peripherals::$name {
            const INDEX: usize = $index;
            fn regs() -> pac::iic::Iic {
                pac::$name
            }
        }
        impl Instance for crate::peripherals::$name {
            const MODULE: crate::shared::Module = crate::shared::Module::$module;
            const CLAIM: u16 = crate::peripheral_index::$name;
            const RXI: Event = Event($event);
            const TXI: Event = Event($event + 1);
            const TEI: Event = Event($event + 2);
            const EEI: Event = Event($event + 3);
        }
    };
}
// Events: IIC0 0x09C..0x09F, IIC1 0x0A1..0x0A4, IIC2 0x0A6..0x0A9 (RXI, TXI, TEI, EEI).
instance!(IIC0, 0, Iic0, 0x09C);
instance!(IIC1, 1, Iic1, 0x0A1);
instance!(IIC2, 2, Iic2, 0x0A6);

#[cfg(not(test))]
fn pclkb() -> Hertz {
    crate::rcc::clocks().pclkb
}
#[cfg(test)]
fn pclkb() -> Hertz {
    unreachable!("host tests construct no I2C")
}

/// This core's clock, for busy-wait budgets.
#[cfg(not(test))]
fn cpu_hz() -> u32 {
    let c = crate::rcc::clocks();
    match crate::cpu::Core::current() {
        crate::cpu::Core::Cpu0 => c.cpu0.0,
        crate::cpu::Core::Cpu1 => c.cpu1.0,
    }
}
#[cfg(test)]
fn cpu_hz() -> u32 {
    1
}

/// An I²C master (7-bit addresses).
///
/// Each transfer is one procedure (39.3.3, 39.3.4) written once: blocking methods run it by
/// polling the status flags, async ones wait for the flags on the IIC's interrupts.
pub struct I2c<'d, M: DriverMode> {
    regs: pac::iic::Iic,
    index: usize,
    claim: u16,
    module: crate::shared::Module,
    rate: BitRate,
    /// The current transfer polls (blocking) instead of waiting on interrupts.
    polling: bool,
    /// Async mode's slots and the events bound to them: RXI, TXI, TEI, EEI.
    irqs: Option<[(crate::pac::Interrupt, Event); 4]>,
    _pins: [Option<PeripheralPin<'d>>; 2],
    _mode: PhantomData<(&'d (), M)>,
}

// ICIER (39.2.8).
const ICIER_TMOIE: u8 = 1 << 0;
const ICIER_ALIE: u8 = 1 << 1;
const ICIER_STIE: u8 = 1 << 2;
const ICIER_SPIE: u8 = 1 << 3;
const ICIER_NAKIE: u8 = 1 << 4;
const ICIER_RIE: u8 = 1 << 5;
const ICIER_TEIE: u8 = 1 << 6;
const ICIER_TIE: u8 = 1 << 7;
/// The error sources every async wait enables (they all raise EEI).
const ICIER_ERRORS: u8 = ICIER_TMOIE | ICIER_ALIE | ICIER_NAKIE;

/// The ICIER sources that signal ICSR2 `flags`.
fn icier_for(flags: u8) -> u8 {
    let mut ie = ICIER_ERRORS;
    if flags & ICSR2_TDRE != 0 {
        ie |= ICIER_TIE;
    }
    if flags & ICSR2_TEND != 0 {
        ie |= ICIER_TEIE;
    }
    if flags & ICSR2_RDRF != 0 {
        ie |= ICIER_RIE;
    }
    if flags & ICSR2_STOP != 0 {
        ie |= ICIER_SPIE;
    }
    if flags & ICSR2_START != 0 {
        ie |= ICIER_STIE;
    }
    ie
}

/// Read-modify-write ICIER, from a task or a handler.
fn modify_icier(r: pac::iic::Iic, f: impl FnOnce(u8) -> u8) {
    critical_section::with(|_| {
        let v = r.icier().read().0;
        r.icier().write_value(pac::iic::regs::Icier(f(v)));
    });
}

macro_rules! handler {
    ($name:ident, $mask:expr, $doc:literal) => {
        #[doc = $doc]
        pub struct $name<T: Instance>(PhantomData<T>);

        impl<T: Instance, I: Interrupt> Handler<I> for $name<T> {
            unsafe fn on_interrupt() {
                // Mask the source and read ICIER back before clearing IR, so a still-asserted
                // event doesn't raise the slot again (39.14 note).
                modify_icier(T::regs(), |v| v & !($mask));
                let _ = T::regs().icier().read();
                icu::clear(I::IRQ);
                WAKERS[T::INDEX].wake();
            }
        }
    };
}
handler!(
    RxiHandler,
    ICIER_RIE,
    "Handler for `T`'s receive-data-full event (`IICn_RXI`)."
);
handler!(
    TxiHandler,
    ICIER_TIE,
    "Handler for `T`'s transmit-data-empty event (`IICn_TXI`)."
);
handler!(
    TeiHandler,
    ICIER_TEIE,
    "Handler for `T`'s transmit-end event (`IICn_TEI`)."
);
handler!(
    EeiHandler,
    ICIER_ERRORS | ICIER_SPIE | ICIER_STIE,
    "Handler for `T`'s error and condition event (`IICn_EEI`: timeout, arbitration lost, NACK, start, stop)."
);

impl<'d> I2c<'d, Blocking> {
    /// A master on `scl` and `sda`. Panics if the pins come from different pin groups (20.6), or if
    /// the other core holds the channel or a pin.
    pub fn new_blocking<T: Instance>(
        peri: Peri<'d, T>,
        scl: Peri<'d, impl SclPin<T>>,
        sda: Peri<'d, impl SdaPin<T>>,
        config: Config,
    ) -> Self {
        Self::new_inner(peri, scl, sda, config)
    }
}

impl<'d> I2c<'d, Async> {
    /// A master on `scl` and `sda` with async transfers: `T`'s four events (RXI, TXI, TEI, EEI)
    /// bound to four slots, one handler type each. Blocking transfers work too. Panics as
    /// [`I2c::new_blocking`] does.
    pub fn new<T: Instance, IR: Interrupt, IT: Interrupt, ITE: Interrupt, IE: Interrupt>(
        peri: Peri<'d, T>,
        scl: Peri<'d, impl SclPin<T>>,
        sda: Peri<'d, impl SdaPin<T>>,
        _irqs: impl Binding<IR, RxiHandler<T>>
        + Binding<IT, TxiHandler<T>>
        + Binding<ITE, TeiHandler<T>>
        + Binding<IE, EeiHandler<T>>
        + 'd,
        config: Config,
    ) -> Self {
        let mut this = Self::new_inner(peri, scl, sda, config);
        let irqs = [
            (IR::IRQ, T::RXI),
            (IT::IRQ, T::TXI),
            (ITE::IRQ, T::TEI),
            (IE::IRQ, T::EEI),
        ];
        for (slot, event) in irqs {
            icu::bind(slot, event);
            icu::clear(slot);
            cortex_m::peripheral::NVIC::unpend(slot);
            // Safety: the matching handler is bound to this slot.
            unsafe { cortex_m::peripheral::NVIC::unmask(slot) };
        }
        this.irqs = Some(irqs);
        this
    }

    /// Write `bytes` to `addr`, waiting on interrupts (see [`I2c::blocking_write`]).
    pub async fn write(&mut self, addr: u8, bytes: &[u8]) -> Result<(), Error> {
        self.polling = false;
        let guard = abort_guard(self.regs, self.rate);
        let r = self.write_inner(addr, bytes).await;
        guard.defuse();
        r
    }

    /// Read from `addr`, waiting on interrupts (see [`I2c::blocking_read`]).
    pub async fn read(&mut self, addr: u8, buf: &mut [u8]) -> Result<(), Error> {
        self.polling = false;
        let guard = abort_guard(self.regs, self.rate);
        let r = self.read_inner(addr, buf).await;
        guard.defuse();
        r
    }

    /// Write then read, waiting on interrupts (see [`I2c::blocking_write_read`]).
    pub async fn write_read(&mut self, addr: u8, bytes: &[u8], buf: &mut [u8]) -> Result<(), Error> {
        self.polling = false;
        let guard = abort_guard(self.regs, self.rate);
        let r = self.write_read_inner(addr, bytes, buf).await;
        guard.defuse();
        r
    }

    /// embedded-hal's transaction, waiting on interrupts (see [`I2c::blocking_transaction`]).
    pub async fn transaction(&mut self, addr: u8, ops: &mut [embedded_hal_1::i2c::Operation<'_>]) -> Result<(), Error> {
        self.polling = false;
        let guard = abort_guard(self.regs, self.rate);
        let r = self.transaction_outer(addr, ops).await;
        guard.defuse();
        r
    }
}

/// Ends a dropped async transfer: interrupts masked, a stop if still master, the module reset if
/// the bus doesn't free (bounded by the hardware timeout).
fn abort_guard(r: pac::iic::Iic, rate: BitRate) -> OnDrop<impl FnOnce()> {
    OnDrop::new(move || {
        r.icier().write_value(pac::iic::regs::Icier(0));
        let cr2 = r.iccr2().read().0;
        let mut stopped = false;
        // A start or restart still pending (ST/RS) can't be stopped: only the reset below ends
        // it. As master: a stop, with the device NACKed off the bus first in receive mode.
        if cr2 & (ICCR2_ST | ICCR2_RS) == 0 && cr2 & ICCR2_MST != 0 {
            request_stop(r, cr2 & ICCR2_TRS == 0, false);
            stopped = poll_stop(r).is_ok();
        }
        // Anything not ended by our own stop condition: reset the module, so no request or held
        // line of ours is left behind.
        if !stopped {
            init_regs(r, rate);
        }
        r.icmr3().write_value(pac::iic::regs::Icmr3(ICMR3_ACKWP));
        r.icmr3().write_value(pac::iic::regs::Icmr3(0));
        r.icsr2()
            .write_value(pac::iic::regs::Icsr2(!(ICSR2_NACKF | ICSR2_STOP)));
    })
}

/// Request a stop condition as master. In receive mode (`receiving`) the device has been ACKed and
/// may be driving the next byte's first bit, so it is NACKed off the bus first: ACKBT, one more
/// byte clocked (if the last one is waiting in ICDRR) and NACKed, then SP before its read (Fig
/// 39.10 step 7). `nacked`: the address was NACKed (NACKE suspended the transfer): SP and a dummy
/// read only (Fig 39.10).
fn request_stop(r: pac::iic::Iic, receiving: bool, nacked: bool) {
    if receiving && !nacked {
        r.icmr3().write_value(pac::iic::regs::Icmr3(ICMR3_WAIT | ICMR3_ACKWP));
        r.icmr3()
            .write_value(pac::iic::regs::Icmr3(ICMR3_WAIT | ICMR3_ACKWP | ICMR3_ACKBT));
        if r.icsr2().read().0 & ICSR2_RDRF != 0 {
            let _ = r.icdrr().read();
        }
        let _ = (0..POLLS).any(|_| r.icsr2().read().0 & (ICSR2_RDRF | ICSR2_TMOF) != 0);
    }
    r.icsr2().write_value(pac::iic::regs::Icsr2(!ICSR2_STOP));
    r.iccr2().write_value(pac::iic::regs::Iccr2(ICCR2_SP));
    if receiving {
        let _ = r.icdrr().read();
    }
}

/// Poll (bounded by the hardware timeout) for the stop condition: `Err` with what ended it
/// otherwise.
fn poll_stop(r: pac::iic::Iic) -> Result<(), Error> {
    for _ in 0..POLLS {
        let s = r.icsr2().read().0;
        if s & ICSR2_STOP != 0 {
            return Ok(());
        }
        if s & ICSR2_TMOF != 0 {
            return Err(Error::Timeout);
        }
        if s & ICSR2_AL != 0 {
            return Err(Error::ArbitrationLost);
        }
    }
    Err(Error::Timeout)
}

/// The initial settings (39.3.2): pins inactive, IIC reset, internal reset, the registers, release.
fn init_regs(r: pac::iic::Iic, b: BitRate) {
    r.iccr1().write_value(pac::iic::regs::Iccr1(0));
    r.iccr1().write_value(pac::iic::regs::Iccr1(ICCR1_IICRST));
    r.iccr1().write_value(pac::iic::regs::Iccr1(ICCR1_ICE | ICCR1_IICRST));
    for y in 0..3 {
        r.sarl(y).write_value(pac::iic::regs::Sarl(0));
        r.saru(y).write_value(pac::iic::regs::Saru(0));
    }
    r.icser().write_value(pac::iic::regs::Icser(0));
    r.icmr1().write_value(pac::iic::regs::Icmr1(b.cks << 4 | ICMR1_BCWP));
    r.icbrh().write_value(pac::iic::regs::Icbrh(ICBR_ONES | b.brh));
    r.icbrl().write_value(pac::iic::regs::Icbrl(ICBR_ONES | b.brl));
    r.icmr2().write_value(pac::iic::regs::Icmr2(ICMR2_TMOL | ICMR2_TMOH));
    r.icmr3().write_value(pac::iic::regs::Icmr3(0));
    let fmpe = if b.fast_plus { ICFER_FMPE } else { 0 };
    r.icfer().write_value(pac::iic::regs::Icfer(
        ICFER_TMOE | ICFER_MALE | ICFER_NACKE | ICFER_NFE | ICFER_SCLE | fmpe,
    ));
    r.icier().write_value(pac::iic::regs::Icier(0));
    r.iccr1().write_value(pac::iic::regs::Iccr1(ICCR1_ICE));
}

impl<'d, M: DriverMode> I2c<'d, M> {
    fn new_inner<T: Instance>(
        _peri: Peri<'d, T>,
        scl: Peri<'d, impl SclPin<T>>,
        sda: Peri<'d, impl SdaPin<T>>,
        config: Config,
    ) -> Self {
        if let Err(GroupMismatch { a, b }) = check_groups(&[("SCL", scl.group()), ("SDA", sda.group())]) {
            panic!(
                "embassy-ra: I2C {} is in pin group _{} but {} in _{}; one IIC's pins must share a group (User's Manual 20.6)",
                a.0, a.1, b.0, b.1
            );
        }
        crate::claim::claim_or_panic(Resource::Peripheral(T::CLAIM));
        let (sp, dp) = (scl.psel(), sda.psel());
        let want = Hertz(config.frequency.0.min(max_rate(scl.group()).0));
        let pins = [
            Some(PeripheralPin::new_with_pull(scl, sp, Drive::Low, config.pullup)),
            Some(PeripheralPin::new_with_pull(sda, dp, Drive::Low, config.pullup)),
        ];
        crate::shared::set_module_stop(T::MODULE, false);
        let this = Self {
            regs: T::regs(),
            index: T::INDEX,
            claim: T::CLAIM,
            module: T::MODULE,
            rate: bit_rate(pclkb(), want),
            polling: true,
            irqs: None,
            _pins: pins,
            _mode: PhantomData,
        };
        init_regs(this.regs, this.rate);
        this
    }

    /// The bus speed the divider gives (at or below [`Config::frequency`]), with SCL edges taken
    /// as instant.
    pub fn frequency(&self) -> Hertz {
        self.rate.actual
    }

    fn icsr2(&self) -> u8 {
        self.regs.icsr2().read().0
    }

    /// Clear ICSR2 flags (write 0 to them, 1 to the rest).
    fn clear(&self, flags: u8) {
        self.regs.icsr2().write_value(pac::iic::regs::Icsr2(!flags));
    }

    /// Wait for any of `flags` in ICSR2, or an error: by polling (bounded, though the hardware
    /// timeout should end any stuck wait first), or on the interrupts (their sources enabled
    /// before the flags are checked, so none is missed).
    async fn wait(&self, flags: u8, address_phase: bool) -> Result<(), Error> {
        let r = self.regs;
        let mut polls = 0u32;
        poll_fn(|cx| {
            if !self.polling {
                WAKERS[self.index].register(cx.waker());
                let ie = icier_for(flags);
                modify_icier(r, |v| v | ie);
            }
            let s = self.icsr2();
            let done = if let Some(e) = classify(s, address_phase) {
                Some(Err(e))
            } else if s & flags != 0 {
                Some(Ok(()))
            } else {
                None
            };
            match done {
                Some(res) => {
                    if !self.polling {
                        modify_icier(r, |v| v & !icier_for(flags));
                    }
                    Poll::Ready(res)
                }
                None => {
                    polls += 1;
                    if self.polling && polls == POLLS {
                        panic!("embassy-ra: I2C wait for {:#x} stuck (ICSR2 {:#x})", flags, s);
                    }
                    if self.polling {
                        cx.waker().wake_by_ref();
                    }
                    Poll::Pending
                }
            }
        })
        .await
    }

    /// Wait for the bus to be free for up to 10 byte times, then request a start condition.
    ///
    /// BBSY stays set for the bus-free time after a stop, so it is polled in 1 µs steps. If it stays
    /// set while both lines are idle high (a start with no stop: a glitch, a device reset part way),
    /// the module is reset once to clear it.
    fn start(&mut self) -> Result<(), Error> {
        let r = self.regs;
        let us = (10 * 9 * 1_000_000 / self.rate.actual.0).max(1);
        let step = (cpu_hz() / 1_000_000).max(1);
        let free = || {
            (0..us).any(|_| {
                let free = r.iccr2().read().0 & ICCR2_BBSY == 0;
                if !free {
                    cortex_m::asm::delay(step);
                }
                free
            })
        };
        if !free() {
            if r.iccr1().read().0 & 0b11 != 0b11 || {
                init_regs(r, self.rate);
                !free()
            } {
                return Err(Error::BusBusy);
            }
        }
        self.clear(0x7F);
        r.iccr2().write_value(pac::iic::regs::Iccr2(ICCR2_ST));
        Ok(())
    }

    /// End a transfer that failed with `e`: a stop condition if still master (with a dummy read
    /// in receive mode, so the IIC lets go of SCL, Fig 39.10), then, if the bus doesn't free, a
    /// reset of the module. Returns `e`.
    async fn fail(&mut self, e: Error) -> Error {
        let r = self.regs;
        let cr2 = r.iccr2().read().0;
        let mut stopped = false;
        if cr2 & (ICCR2_ST | ICCR2_RS) == 0 && cr2 & ICCR2_MST != 0 {
            request_stop(r, cr2 & ICCR2_TRS == 0, matches!(e, Error::Nack(NackSource::Address)));
            stopped = self.wait_stop().await.is_ok();
        }
        if !stopped {
            init_regs(r, self.rate);
        }
        self.finish_flags();
        e
    }

    /// Wait (bounded by the hardware timeout) for the stop condition; what ended it otherwise.
    async fn wait_stop(&self) -> Result<(), Error> {
        match self.wait(ICSR2_STOP, false).await {
            // A NACK flag left from the transfer doesn't stop the stop condition.
            Err(Error::Nack(_)) => {
                self.clear(ICSR2_NACKF);
                self.wait(ICSR2_STOP, false).await
            }
            r => r,
        }
    }

    /// After a stop: NACKF and STOP cleared, ACKBT and WAIT back to 0 (39.3.3 step 7).
    fn finish_flags(&self) {
        let r = self.regs;
        r.icmr3().write_value(pac::iic::regs::Icmr3(ICMR3_ACKWP));
        r.icmr3().write_value(pac::iic::regs::Icmr3(0));
        self.clear(ICSR2_NACKF | ICSR2_STOP);
    }

    /// A restart condition after a completed send (39.11.2, Fig 39.46): START cleared, RS, then
    /// wait for START (and RS back to 0) before the next address byte goes to ICDRT.
    async fn restart(&mut self) -> Result<(), Error> {
        self.clear(ICSR2_START);
        self.regs.iccr2().write_value(pac::iic::regs::Iccr2(ICCR2_RS));
        self.wait(ICSR2_START, true).await?;
        for _ in 0..POLLS {
            if self.regs.iccr2().read().0 & ICCR2_RS == 0 {
                return Ok(());
            }
        }
        panic!("embassy-ra: I2C restart stuck");
    }

    /// Request a stop condition and wait for it.
    async fn stop(&mut self) -> Result<(), Error> {
        self.clear(ICSR2_STOP);
        self.regs.iccr2().write_value(pac::iic::regs::Iccr2(ICCR2_SP));
        if let Err(e) = self.wait_stop().await {
            return Err(self.fail(e).await);
        }
        self.finish_flags();
        Ok(())
    }

    /// The address byte (write) after a (re)start: TEND after it, so a NACK is the address's.
    async fn send_address(&mut self, addr: u8) -> Result<(), Error> {
        self.wait(ICSR2_TDRE, true).await?;
        self.regs.icdrt().write_value(pac::iic::regs::Icdrt(addr << 1));
        self.wait(ICSR2_TEND, true).await
    }

    /// Data bytes after the address: TDRE before each (a NACK then is the previous byte's).
    async fn send_bytes(&mut self, bytes: &[u8]) -> Result<(), Error> {
        for &b in bytes {
            self.wait(ICSR2_TDRE, false).await?;
            self.regs.icdrt().write_value(pac::iic::regs::Icdrt(b));
        }
        Ok(())
    }

    /// Set ACKBT (NACK the next byte), keeping WAIT.
    fn nack_next(&self) {
        let r = self.regs;
        r.icmr3().write_value(pac::iic::regs::Icmr3(ICMR3_WAIT | ICMR3_ACKWP));
        r.icmr3()
            .write_value(pac::iic::regs::Icmr3(ICMR3_WAIT | ICMR3_ACKWP | ICMR3_ACKBT));
    }

    /// The address byte (read) after a (re)start, then the bytes of every `Read` in `ops` as one
    /// receive. WAIT holds SCL after each byte until ICDRR is read; the last byte is NACKed (ACKBT
    /// set before it is clocked), as embedded-hal requires before a stop or a restart. With
    /// `end_stop`, SP is requested before the last byte is read and the stop awaited (39.3.4, Fig
    /// 39.11); otherwise RS is requested there, and the restart awaited (39.11.2).
    async fn receive(&mut self, addr: u8, ops: &mut [Operation<'_>], end_stop: bool) -> Result<(), Error> {
        let r = self.regs;
        self.wait(ICSR2_TDRE, true).await?;
        r.icdrt().write_value(pac::iic::regs::Icdrt(addr << 1 | 1));
        self.wait(ICSR2_RDRF, true).await?;
        let total: usize = ops
            .iter()
            .map(|o| if let Operation::Read(b) = o { b.len() } else { 0 })
            .sum();
        r.icmr3().write_value(pac::iic::regs::Icmr3(ICMR3_WAIT));
        if total == 1 {
            self.nack_next();
        }
        let _ = r.icdrr().read(); // dummy read: starts the first byte
        let mut k = 0;
        for op in ops.iter_mut() {
            let Operation::Read(buf) = op else { continue };
            for byte in buf.iter_mut() {
                self.wait(ICSR2_RDRF, false).await?;
                if k + 2 == total {
                    self.nack_next();
                }
                if k + 1 == total {
                    if end_stop {
                        self.clear(ICSR2_STOP);
                        r.iccr2().write_value(pac::iic::regs::Iccr2(ICCR2_SP));
                    } else {
                        self.clear(ICSR2_START);
                        r.iccr2().write_value(pac::iic::regs::Iccr2(ICCR2_RS));
                    }
                }
                *byte = r.icdrr().read().0;
                k += 1;
            }
        }
        if end_stop {
            self.wait_stop().await?;
            self.finish_flags();
        } else {
            self.wait(ICSR2_START, true).await?;
            if !(0..POLLS).any(|_| r.iccr2().read().0 & ICCR2_RS == 0) {
                panic!("embassy-ra: I2C restart stuck");
            }
            r.icmr3().write_value(pac::iic::regs::Icmr3(ICMR3_ACKWP));
            r.icmr3().write_value(pac::iic::regs::Icmr3(0));
        }
        Ok(())
    }

    async fn write_inner(&mut self, addr: u8, bytes: &[u8]) -> Result<(), Error> {
        self.start()?;
        let r = async {
            self.send_address(addr).await?;
            self.send_bytes(bytes).await?;
            self.wait(ICSR2_TEND, false).await
        }
        .await;
        match r {
            Ok(()) => self.stop().await,
            Err(e) => Err(self.fail(e).await),
        }
    }

    async fn read_inner(&mut self, addr: u8, buf: &mut [u8]) -> Result<(), Error> {
        if buf.is_empty() {
            return Err(Error::ZeroLengthRead);
        }
        self.start()?;
        match self.receive(addr, &mut [Operation::Read(buf)], true).await {
            Ok(()) => Ok(()),
            Err(e) => Err(self.fail(e).await),
        }
    }

    async fn write_read_inner(&mut self, addr: u8, bytes: &[u8], buf: &mut [u8]) -> Result<(), Error> {
        if buf.is_empty() {
            return Err(Error::ZeroLengthRead);
        }
        self.start()?;
        let r = async {
            self.send_address(addr).await?;
            self.send_bytes(bytes).await?;
            self.wait(ICSR2_TEND, false).await?;
            self.restart().await?;
            self.receive(addr, &mut [Operation::Read(buf)], true).await
        }
        .await;
        match r {
            Ok(()) => Ok(()),
            Err(e) => Err(self.fail(e).await),
        }
    }

    /// A start, the operations with a restart where the direction changes (consecutive
    /// same-direction operations run as one), and a stop.
    async fn transaction_outer(&mut self, addr: u8, ops: &mut [Operation<'_>]) -> Result<(), Error> {
        if ops.iter().any(|o| matches!(o, Operation::Read(b) if b.is_empty())) {
            return Err(Error::ZeroLengthRead);
        }
        if ops.is_empty() {
            return Ok(());
        }
        self.start()?;
        match self.transaction_inner(addr, ops).await {
            Ok(()) => Ok(()),
            Err(e) => Err(self.fail(e).await),
        }
    }

    async fn transaction_inner(&mut self, addr: u8, ops: &mut [Operation<'_>]) -> Result<(), Error> {
        let n = ops.len();
        let mut i = 0;
        // A read run ends with its own restart (before its last byte is read); a write run needs
        // one before the next operation.
        let mut restart_due = false;
        while i < n {
            if restart_due {
                self.restart().await?;
            }
            if matches!(ops[i], Operation::Write(_)) {
                self.send_address(addr).await?;
                while i < n {
                    let Operation::Write(bytes) = &ops[i] else { break };
                    self.send_bytes(bytes).await?;
                    i += 1;
                }
                self.wait(ICSR2_TEND, false).await?;
                if i == n {
                    return self.stop().await;
                }
                restart_due = true;
            } else {
                let start = i;
                while i < n && matches!(ops[i], Operation::Read(_)) {
                    i += 1;
                }
                self.receive(addr, &mut ops[start..i], i == n).await?;
                restart_due = false;
            }
        }
        Ok(())
    }

    /// Write `bytes` to `addr` (an empty `bytes` sends just the address: a probe).
    pub fn blocking_write(&mut self, addr: u8, bytes: &[u8]) -> Result<(), Error> {
        self.polling = true;
        embassy_futures::block_on(self.write_inner(addr, bytes))
    }

    /// Read `buf.len()` (at least 1) bytes from `addr`.
    pub fn blocking_read(&mut self, addr: u8, buf: &mut [u8]) -> Result<(), Error> {
        self.polling = true;
        embassy_futures::block_on(self.read_inner(addr, buf))
    }

    /// Write `bytes`, then (after a restart) read `buf.len()` (at least 1) bytes, from `addr`.
    pub fn blocking_write_read(&mut self, addr: u8, bytes: &[u8], buf: &mut [u8]) -> Result<(), Error> {
        self.polling = true;
        embassy_futures::block_on(self.write_read_inner(addr, bytes, buf))
    }

    /// embedded-hal's transaction: a start, the operations with a restart where the direction
    /// changes (consecutive same-direction operations run as one), and a stop.
    pub fn blocking_transaction(
        &mut self,
        addr: u8,
        ops: &mut [embedded_hal_1::i2c::Operation<'_>],
    ) -> Result<(), Error> {
        self.polling = true;
        embassy_futures::block_on(self.transaction_outer(addr, ops))
    }
}

impl<M: DriverMode> Drop for I2c<'_, M> {
    fn drop(&mut self) {
        let r = self.regs;
        r.icier().write_value(pac::iic::regs::Icier(0));
        if let Some(irqs) = self.irqs {
            for (slot, event) in irqs {
                cortex_m::peripheral::NVIC::mask(slot);
                icu::unbind(slot, event);
                icu::clear(slot);
                cortex_m::peripheral::NVIC::unpend(slot);
            }
        }
        r.iccr1().write_value(pac::iic::regs::Iccr1(0));
        crate::shared::set_module_stop(self.module, true);
        // The pins go back to their reset state (PeripheralPin's drop), then the channel is free.
        for p in &mut self._pins {
            *p = None;
        }
        crate::claim::release_own(Resource::Peripheral(self.claim));
    }
}

impl<M: DriverMode> embedded_hal_1::i2c::ErrorType for I2c<'_, M> {
    type Error = Error;
}

impl<M: DriverMode> embedded_hal_1::i2c::I2c for I2c<'_, M> {
    fn transaction(&mut self, address: u8, operations: &mut [embedded_hal_1::i2c::Operation<'_>]) -> Result<(), Error> {
        self.blocking_transaction(address, operations)
    }
}

impl embedded_hal_async::i2c::I2c for I2c<'_, Async> {
    async fn transaction(
        &mut self,
        address: u8,
        operations: &mut [embedded_hal_1::i2c::Operation<'_>],
    ) -> Result<(), Error> {
        I2c::transaction(self, address, operations).await
    }
}

macro_rules! pin_trait {
    ($trait:ident, $what:literal) => {
        #[doc = concat!("A pin that can carry `T`'s ", $what, ".")]
        pub trait $trait<T: Instance>: crate::gpio::Pin {
            /// PmnPFS.PSEL for the function.
            fn psel(&self) -> u8;
            /// The pin group (`_A`, `_B`), if the function has one.
            fn group(&self) -> Option<char>;
        }
    };
}
pin_trait!(SclPin, "SCL");
pin_trait!(SdaPin, "SDA");

macro_rules! impl_i2c_pin {
    ($pin:ident, $inst:ident, $trait:ident, $psel:expr, $group:expr) => {
        impl $trait<crate::peripherals::$inst> for crate::peripherals::$pin {
            fn psel(&self) -> u8 {
                $psel
            }
            fn group(&self) -> Option<char> {
                $group
            }
        }
    };
}
foreach_i2c_pin!(impl_i2c_pin);

#[cfg(test)]
mod tests {
    use super::*;

    const PCLKB: Hertz = Hertz(62_500_000);

    /// SCL low and high times in ns for a [`BitRate`] (formula (5)/(3), tr = tf = 0).
    fn times(b: &BitRate, pclkb: Hertz) -> (u64, u64) {
        let f = (pclkb.0 >> b.cks) as u64;
        let c = if b.cks == 0 { 4 } else { 3 };
        let ns = |n: u64| n * 1_000_000_000 / f;
        (ns(b.brl as u64 + c), ns(b.brh as u64 + c))
    }

    fn check(b: &BitRate, pclkb: Hertz, want: u32, min_low: u64, min_high: u64) {
        let (lo, hi) = times(b, pclkb);
        assert!(b.actual.0 <= want, "{want}: {:?}", b);
        assert!(lo >= min_low && hi >= min_high, "{want}: low {lo} high {hi} {:?}", b);
        assert!(b.brl <= 31 && b.brh <= 31 && b.brh >= 2 && b.brl >= 2, "{:?}", b);
        let f = (pclkb.0 >> b.cks) as u64;
        let c = if b.cks == 0 { 4 } else { 3 };
        assert_eq!(b.actual.0 as u64, f / (b.brl as u64 + b.brh as u64 + 2 * c));
    }

    #[test]
    fn bit_rate_standard() {
        let b = bit_rate(PCLKB, Hertz::khz(100));
        check(&b, PCLKB, 100_000, 4_700, 4_000);
        assert!(b.actual.0 >= 90_000, "{:?}", b);
    }

    #[test]
    fn bit_rate_fast() {
        let b = bit_rate(PCLKB, Hertz::khz(400));
        check(&b, PCLKB, 400_000, 1_300, 600);
        assert!(b.actual.0 >= 360_000, "{:?}", b);
    }

    #[test]
    fn bit_rate_fast_plus() {
        let b = bit_rate(PCLKB, Hertz::mhz(1));
        check(&b, PCLKB, 1_000_000, 500, 260);
        assert_eq!(bit_rate(PCLKB, Hertz::mhz(3)), b);
    }

    #[test]
    fn bit_rate_slow() {
        let b = bit_rate(PCLKB, Hertz::khz(10));
        check(&b, PCLKB, 10_000, 4_700, 4_000);
    }

    #[test]
    fn bit_rate_never_above() {
        for pclkb in [PCLKB, Hertz(31_250_000)] {
            for want in [50_000, 123_000, 333_000, 401_000, 777_000] {
                let b = bit_rate(pclkb, Hertz(want));
                assert!(b.actual.0 <= want, "{pclkb:?} {want}: {:?}", b);
            }
        }
    }

    #[test]
    fn bit_rate_longest_timeout() {
        // Of the CKS values giving the same rate, the largest (the hardware timeout is 65536 IICφ
        // cycles): at 100 kHz, CKS 5 (33.6 ms) rather than CKS 4 (16.8 ms).
        assert_eq!(bit_rate(PCLKB, Hertz::khz(100)).cks, 5);
    }

    #[test]
    fn bit_rate_brl_minimum() {
        // BRL > nf as well as BRH (39.2.15): a slow PCLKB at a high rate.
        let b = bit_rate(Hertz::mhz(4), Hertz::mhz(1));
        assert!(b.brl >= 2 && b.brh >= 2, "{:?}", b);
    }

    #[test]
    fn bit_rate_slowest() {
        // Below the slowest setting: the slowest (CKS 7, BRL = BRH = 31), not a panic.
        let b = bit_rate(PCLKB, Hertz::khz(1));
        assert_eq!((b.cks, b.brl, b.brh), (7, 31, 31));
    }

    #[test]
    fn fast_plus_needs_group_a() {
        // Fm+ is only on the _A pins (39.2.6 note 1).
        assert_eq!(super::max_rate(Some('A')), Hertz::mhz(1));
        assert_eq!(super::max_rate(Some('B')), Hertz::khz(400));
        assert_eq!(super::max_rate(None), Hertz::khz(400));
    }

    #[test]
    fn classify() {
        const TMOF: u8 = 1 << 0;
        const AL: u8 = 1 << 1;
        const NACKF: u8 = 1 << 4;
        assert_eq!(super::classify(TMOF, false), Some(Error::Timeout));
        assert_eq!(super::classify(AL, true), Some(Error::ArbitrationLost));
        assert_eq!(super::classify(NACKF, true), Some(Error::Nack(NackSource::Address)));
        assert_eq!(super::classify(NACKF, false), Some(Error::Nack(NackSource::Data)));
        assert_eq!(super::classify(0, true), None);
        assert_eq!(super::classify(TMOF | NACKF, true), Some(Error::Timeout));
    }
}

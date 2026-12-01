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

use core::marker::PhantomData;

use embassy_hal_internal::Peri;
use embassy_sync::waitqueue::AtomicWaker;

use crate::claim::Resource;
use crate::gpio::{Drive, GroupMismatch, PeripheralPin, check_groups};
use crate::icu::Event;
use crate::mode::{Blocking, Mode as DriverMode};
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
    /// The fastest bus speed wanted (at most 1 MHz): the driver takes the fastest rate at or
    /// below it that meets its mode's SCL timing ([`I2c::frequency`] reports it).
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
/// = (BRH + c) / IICφ, c = 4 for CKS = 0 and 3 otherwise (39.2.16 formulas (3), (5)).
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
        low = low.max(c);
        let (brl, brh) = (low - c, high - c);
        if brl > 31 || brh > 31 || brh < 2 {
            continue;
        }
        let actual = Hertz((f / (low + high)) as u32);
        if actual.0 <= want && best.is_none_or(|b| actual.0 > b.actual.0) {
            best = Some(BitRate {
                cks,
                brh: brh as u8,
                brl: brl as u8,
                actual,
                fast_plus: want > 400_000,
            });
        }
    }
    best.unwrap_or_else(|| panic!("embassy-ra: no I2C bit rate for {} Hz from PCLKB {} Hz", want, pclkb.0))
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
    /// MSTPCRB bit (11.2): MSTPB9 for IIC0, 8 for IIC1, 7 for IIC2.
    const MSTPB: u32;
    /// The claim table's index for the channel.
    const CLAIM: u16;
    /// IICn_RXI, IICn_TXI, IICn_TEI, IICn_EEI (Table 14.5).
    const RXI: Event;
    const TXI: Event;
    const TEI: Event;
    const EEI: Event;
}

macro_rules! instance {
    ($name:ident, $index:expr, $mstpb:expr, $event:expr) => {
        impl sealed::Instance for crate::peripherals::$name {
            const INDEX: usize = $index;
            fn regs() -> pac::iic::Iic {
                pac::$name
            }
        }
        impl Instance for crate::peripherals::$name {
            const MSTPB: u32 = $mstpb;
            const CLAIM: u16 = crate::peripheral_index::$name;
            const RXI: Event = Event($event);
            const TXI: Event = Event($event + 1);
            const TEI: Event = Event($event + 2);
            const EEI: Event = Event($event + 3);
        }
    };
}
// Events: IIC0 0x09C..0x09F, IIC1 0x0A1..0x0A4, IIC2 0x0A6..0x0A9 (RXI, TXI, TEI, EEI).
instance!(IIC0, 0, 9, 0x09C);
instance!(IIC1, 1, 8, 0x0A1);
instance!(IIC2, 2, 7, 0x0A6);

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
pub struct I2c<'d, M: DriverMode> {
    regs: pac::iic::Iic,
    index: usize,
    claim: u16,
    mstpb: u32,
    rate: BitRate,
    _pins: [PeripheralPin<'d>; 2],
    _mode: PhantomData<(&'d (), M)>,
}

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
        let pins = [
            PeripheralPin::new_with_pull(scl, sp, Drive::Low, config.pullup),
            PeripheralPin::new_with_pull(sda, dp, Drive::Low, config.pullup),
        ];
        crate::shared::modify_mstp(crate::shared::MstpReg::B, |v| v & !(1 << T::MSTPB));
        let mut this = Self {
            regs: T::regs(),
            index: T::INDEX,
            claim: T::CLAIM,
            mstpb: T::MSTPB,
            rate: bit_rate(pclkb(), config.frequency),
            _pins: pins,
            _mode: PhantomData,
        };
        this.init();
        this
    }

    /// The initial settings (39.3.2): pins inactive, IIC reset, internal reset, the registers,
    /// release.
    fn init(&mut self) {
        let r = self.regs;
        let b = self.rate;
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

    /// Wait for any of `flags` in ICSR2, or an error.
    fn wait(&self, flags: u8, address_phase: bool) -> Result<(), Error> {
        for _ in 0..POLLS {
            let s = self.icsr2();
            if let Some(e) = classify(s, address_phase) {
                return Err(e);
            }
            if s & flags != 0 {
                return Ok(());
            }
        }
        panic!(
            "embassy-ra: I2C wait for {:#x} stuck (ICSR2 {:#x})",
            flags,
            self.icsr2()
        );
    }

    /// Wait for the bus to be free for up to 10 byte times, then request a start condition.
    fn start(&mut self) -> Result<(), Error> {
        let r = self.regs;
        let byte_cycles = (cpu_hz() as u64 * 9 / self.rate.actual.0 as u64) as u32;
        if (0..10).all(|_| {
            let busy = r.iccr2().read().0 & ICCR2_BBSY != 0;
            if busy {
                cortex_m::asm::delay(byte_cycles);
            }
            busy
        }) {
            return Err(Error::BusBusy);
        }
        self.clear(0x7F);
        r.iccr2().write_value(pac::iic::regs::Iccr2(ICCR2_ST));
        Ok(())
    }

    /// End a transfer that failed with `e`: a stop condition if still master (with a dummy read
    /// in receive mode, so the IIC lets go of SCL, Fig 39.10), then, if the bus doesn't free, a
    /// reset of the module. Returns `e`.
    fn fail(&mut self, e: Error) -> Error {
        let r = self.regs;
        let cr2 = r.iccr2().read().0;
        let mut stopped = false;
        if cr2 & ICCR2_MST != 0 {
            r.iccr2().write_value(pac::iic::regs::Iccr2(ICCR2_SP));
            if cr2 & ICCR2_TRS == 0 {
                let _ = r.icdrr().read();
            }
            stopped = self.wait_stop();
        }
        if !stopped && r.iccr2().read().0 & ICCR2_BBSY != 0 || self.icsr2() & ICSR2_TMOF != 0 {
            self.init();
        }
        self.finish_flags();
        e
    }

    /// Wait (bounded by the hardware timeout) for the stop condition; false if it didn't come.
    fn wait_stop(&self) -> bool {
        for _ in 0..POLLS {
            let s = self.icsr2();
            if s & ICSR2_STOP != 0 {
                return true;
            }
            if s & ICSR2_TMOF != 0 {
                return false;
            }
        }
        false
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
    fn restart(&mut self) -> Result<(), Error> {
        self.clear(ICSR2_START);
        self.regs.iccr2().write_value(pac::iic::regs::Iccr2(ICCR2_RS));
        self.wait(ICSR2_START, true)?;
        for _ in 0..POLLS {
            if self.regs.iccr2().read().0 & ICCR2_RS == 0 {
                return Ok(());
            }
        }
        panic!("embassy-ra: I2C restart stuck");
    }

    /// Request a stop condition and wait for it.
    fn stop(&mut self) -> Result<(), Error> {
        self.regs.iccr2().write_value(pac::iic::regs::Iccr2(ICCR2_SP));
        if !self.wait_stop() {
            return Err(self.fail(Error::Timeout));
        }
        self.finish_flags();
        Ok(())
    }

    /// The address byte and `bytes`, after a (re)start: TEND after the address (so a NACK is
    /// the address's), TDRE before each byte, TEND after the last (39.3.3).
    fn send(&mut self, addr: u8, bytes: &[u8]) -> Result<(), Error> {
        let r = self.regs;
        self.wait(ICSR2_TDRE, true)?;
        r.icdrt().write_value(pac::iic::regs::Icdrt(addr << 1));
        self.wait(ICSR2_TEND, true)?;
        for &b in bytes {
            self.wait(ICSR2_TDRE, false)?;
            r.icdrt().write_value(pac::iic::regs::Icdrt(b));
        }
        self.wait(ICSR2_TEND, false)
    }

    /// The address byte (read) and `buf.len()` bytes, after a (re)start, ending with the stop
    /// condition: WAIT holds SCL after each byte until ICDRR is read; the last byte is NACKed
    /// (ACKBT set before it is clocked) and SP is requested before it is read (39.3.4, Fig 39.11).
    fn receive(&mut self, addr: u8, buf: &mut [u8]) -> Result<(), Error> {
        let r = self.regs;
        self.wait(ICSR2_TDRE, true)?;
        r.icdrt().write_value(pac::iic::regs::Icdrt(addr << 1 | 1));
        self.wait(ICSR2_RDRF, true)?;
        let n = buf.len();
        let nack_next = |r: pac::iic::Iic| {
            r.icmr3().write_value(pac::iic::regs::Icmr3(ICMR3_WAIT | ICMR3_ACKWP));
            r.icmr3()
                .write_value(pac::iic::regs::Icmr3(ICMR3_WAIT | ICMR3_ACKWP | ICMR3_ACKBT));
        };
        r.icmr3().write_value(pac::iic::regs::Icmr3(ICMR3_WAIT));
        if n == 1 {
            nack_next(r);
        }
        let _ = r.icdrr().read(); // dummy read: starts the first byte
        for i in 0..n {
            self.wait(ICSR2_RDRF, false)?;
            if i + 2 == n {
                nack_next(r);
            }
            if i + 1 == n {
                r.iccr2().write_value(pac::iic::regs::Iccr2(ICCR2_SP));
            }
            buf[i] = r.icdrr().read().0;
        }
        if !self.wait_stop() {
            return Err(self.fail(Error::Timeout));
        }
        self.finish_flags();
        Ok(())
    }

    /// Write `bytes` to `addr` (an empty `bytes` sends just the address: a probe).
    pub fn blocking_write(&mut self, addr: u8, bytes: &[u8]) -> Result<(), Error> {
        self.start()?;
        match self.send(addr, bytes) {
            Ok(()) => self.stop(),
            Err(e) => Err(self.fail(e)),
        }
    }

    /// Read `buf.len()` (at least 1) bytes from `addr`.
    pub fn blocking_read(&mut self, addr: u8, buf: &mut [u8]) -> Result<(), Error> {
        if buf.is_empty() {
            return Err(Error::ZeroLengthRead);
        }
        self.start()?;
        self.receive(addr, buf).map_err(|e| self.fail(e))
    }

    /// Write `bytes`, then (after a restart) read `buf.len()` (at least 1) bytes, from `addr`.
    pub fn blocking_write_read(&mut self, addr: u8, bytes: &[u8], buf: &mut [u8]) -> Result<(), Error> {
        if buf.is_empty() {
            return Err(Error::ZeroLengthRead);
        }
        self.start()?;
        let r = self.send(addr, bytes).and_then(|()| {
            self.restart()?;
            self.receive(addr, buf)
        });
        r.map_err(|e| self.fail(e))
    }
}

impl<M: DriverMode> Drop for I2c<'_, M> {
    fn drop(&mut self) {
        self.regs.icier().write_value(pac::iic::regs::Icier(0));
        self.regs.iccr1().write_value(pac::iic::regs::Iccr1(0));
        crate::shared::modify_mstp(crate::shared::MstpReg::B, |v| v | (1 << self.mstpb));
        // The pins go back to their reset state (PeripheralPin's drop), then the channel is free.
        crate::claim::release_own(Resource::Peripheral(self.claim));
    }
}

impl<M: DriverMode> embedded_hal_1::i2c::ErrorType for I2c<'_, M> {
    type Error = Error;
}

impl<M: DriverMode> embedded_hal_1::i2c::I2c for I2c<'_, M> {
    fn read(&mut self, address: u8, read: &mut [u8]) -> Result<(), Error> {
        self.blocking_read(address, read)
    }

    fn write(&mut self, address: u8, write: &[u8]) -> Result<(), Error> {
        self.blocking_write(address, write)
    }

    fn write_read(&mut self, address: u8, write: &[u8], read: &mut [u8]) -> Result<(), Error> {
        self.blocking_write_read(address, write, read)
    }

    fn transaction(&mut self, address: u8, operations: &mut [embedded_hal_1::i2c::Operation<'_>]) -> Result<(), Error> {
        self.blocking_transaction(address, operations)
    }
}

impl<'d, M: DriverMode> I2c<'d, M> {
    /// embedded-hal's transaction: a start, the operations with a restart where the direction
    /// changes (consecutive same-direction operations run as one), and a stop.
    pub fn blocking_transaction(
        &mut self,
        addr: u8,
        ops: &mut [embedded_hal_1::i2c::Operation<'_>],
    ) -> Result<(), Error> {
        use embedded_hal_1::i2c::Operation;
        if ops.iter().any(|o| matches!(o, Operation::Read(b) if b.is_empty())) {
            return Err(Error::ZeroLengthRead);
        }
        if ops.is_empty() {
            return Ok(());
        }
        self.start()?;
        let res = self.transaction_inner(addr, ops);
        res.map_err(|e| self.fail(e))
    }

    fn transaction_inner(&mut self, addr: u8, ops: &mut [embedded_hal_1::i2c::Operation<'_>]) -> Result<(), Error> {
        use embedded_hal_1::i2c::Operation;
        let r = self.regs;
        let n = ops.len();
        let mut i = 0;
        while i < n {
            let first = i == 0;
            if !first {
                self.restart()?;
            }
            match &mut ops[i] {
                Operation::Write(_) => {
                    // Address once, then every consecutive write's bytes.
                    self.wait(ICSR2_TDRE, true)?;
                    r.icdrt().write_value(pac::iic::regs::Icdrt(addr << 1));
                    self.wait(ICSR2_TEND, true)?;
                    while i < n {
                        let Operation::Write(bytes) = &ops[i] else { break };
                        for &b in bytes.iter() {
                            self.wait(ICSR2_TDRE, false)?;
                            r.icdrt().write_value(pac::iic::regs::Icdrt(b));
                        }
                        i += 1;
                    }
                    self.wait(ICSR2_TEND, false)?;
                    if i == n {
                        return self.stop();
                    }
                }
                Operation::Read(_) => {
                    // Consecutive reads are one receive; only a run at the end can stop, so a run
                    // in the middle receives into each buffer in turn too.
                    let start = i;
                    while i < n && matches!(ops[i], Operation::Read(_)) {
                        i += 1;
                    }
                    if i == n && start + 1 == n {
                        let Operation::Read(buf) = &mut ops[start] else {
                            unreachable!()
                        };
                        return self.receive(addr, buf);
                    }
                    self.receive_chain(addr, &mut ops[start..i], i == n)?;
                    if i == n {
                        return Ok(());
                    }
                }
            }
        }
        Ok(())
    }

    /// Several read buffers as one receive (no restarts between them). With `last`, the final
    /// byte is NACKed and the stop condition issued; otherwise every byte is ACKed and the bus
    /// is held for the next restart.
    fn receive_chain(
        &mut self,
        addr: u8,
        ops: &mut [embedded_hal_1::i2c::Operation<'_>],
        last: bool,
    ) -> Result<(), Error> {
        use embedded_hal_1::i2c::Operation;
        let r = self.regs;
        self.wait(ICSR2_TDRE, true)?;
        r.icdrt().write_value(pac::iic::regs::Icdrt(addr << 1 | 1));
        self.wait(ICSR2_RDRF, true)?;
        let total: usize = ops
            .iter()
            .map(|o| if let Operation::Read(b) = o { b.len() } else { 0 })
            .sum();
        let nack_next = |r: pac::iic::Iic| {
            r.icmr3().write_value(pac::iic::regs::Icmr3(ICMR3_WAIT | ICMR3_ACKWP));
            r.icmr3()
                .write_value(pac::iic::regs::Icmr3(ICMR3_WAIT | ICMR3_ACKWP | ICMR3_ACKBT));
        };
        r.icmr3().write_value(pac::iic::regs::Icmr3(ICMR3_WAIT));
        if last && total == 1 {
            nack_next(r);
        }
        let _ = r.icdrr().read();
        let mut k = 0;
        for op in ops.iter_mut() {
            let Operation::Read(buf) = op else { continue };
            for byte in buf.iter_mut() {
                self.wait(ICSR2_RDRF, false)?;
                if last && k + 2 == total {
                    nack_next(r);
                }
                if last && k + 1 == total {
                    r.iccr2().write_value(pac::iic::regs::Iccr2(ICCR2_SP));
                }
                *byte = r.icdrr().read().0;
                k += 1;
            }
        }
        if last {
            if !self.wait_stop() {
                return Err(Error::Timeout);
            }
            self.finish_flags();
        }
        Ok(())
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
        assert!(b.brl <= 31 && b.brh <= 31 && b.brh >= 2, "{:?}", b);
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

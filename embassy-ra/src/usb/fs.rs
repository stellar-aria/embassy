//! USBFS (section 36): full speed, 16-bit FIFO port, fixed pipe buffers, USBCLK = 48 MHz.

use embassy_hal_internal::Peri;

use super::driver::{Driver, InterruptHandler, Regs, SYSCFG, SYSCFG_DPRPU, SYSCFG_USBE, State, vbus_pin};
use super::pipes::Speed;
use super::{Instance, VbusPin, sealed};
use crate::gpio::{Drive, PeripheralPin};
use crate::icu::Event;
use crate::interrupt::typelevel::{Binding, Interrupt};
use crate::pac;
use crate::peripherals::{P814, P815, USBFS};

static STATE: State = State::new();
// SYSCFG (36.2.1): DRPD 5, DCFM 6 (0: device).
const SYSCFG_DRPD: u16 = 1 << 5;
const SYSCFG_DCFM: u16 = 1 << 6;
/// USB_DP / USB_DM on P814 / P815 (PSEL 19).
const PSEL_USB: u8 = 19;

impl sealed::Instance for USBFS {
    const INDEX: u16 = crate::peripheral_index::USBFS;
    /// USBFS_USBI (Table 14.5).
    const EVENT: Event = Event(0x09A);
    const HS: bool = false;
    /// MBW = 1: 16-bit FIFO access (36.2.7).
    const MBW: u16 = 1 << 10;
    /// DTLN[8:0] (36.2.9).
    const DTLN_MASK: u16 = 0x1FF;

    fn regs() -> Regs {
        Regs(pac::USBFS.as_ptr() as usize)
    }

    fn state() -> &'static State {
        &STATE
    }

    fn start(_cap: Speed) {
        // 36.3.1: USBCLK, module stop off, SCKE = 1 (read back); then device mode, no pull-down,
        // USBE.
        super::usbfs_clock_on();
        let r = Self::regs();
        r.modify(SYSCFG, |v| v & !(SYSCFG_DCFM | SYSCFG_DRPD | SYSCFG_DPRPU));
        r.modify(SYSCFG, |v| v | SYSCFG_USBE);
    }

    fn stop() {
        let r = Self::regs();
        r.modify(SYSCFG, |v| v & !(SYSCFG_DPRPU | SYSCFG_USBE));
        super::usbfs_clock_off();
    }

    fn attach() {
        Self::regs().modify(SYSCFG, |v| v | SYSCFG_DPRPU);
    }

    fn after_reset() {
        Self::regs().write(super::driver::DCPMAXP, 64);
    }

    fn read_fifo(r: Regs, buf: &mut [u8]) {
        // 16-bit reads, byte N in [7:0] and N + 1 in [15:8] (BIGEND = 0, Table 36.5); an odd last
        // byte comes in the low half of a last halfword.
        let mut chunks = buf.chunks_exact_mut(2);
        for c in &mut chunks {
            c.copy_from_slice(&r.read(super::driver::CFIFO).to_le_bytes());
        }
        if let [last] = chunks.into_remainder() {
            *last = r.read(super::driver::CFIFO) as u8;
        }
    }

    fn write_fifo(r: Regs, data: &[u8]) {
        // 16-bit writes; an odd last byte as one 8-bit access at the low lane (byte access is
        // allowed with MBW = 1, 36.2.7).
        let mut chunks = data.chunks_exact(2);
        for c in &mut chunks {
            r.write(super::driver::CFIFO, u16::from_le_bytes([c[0], c[1]]));
        }
        if let [last] = chunks.remainder() {
            r.write8(super::driver::CFIFO, *last);
        }
    }
}

impl Instance for USBFS {}

impl<'d> Driver<'d, USBFS> {
    /// USBFS as a full-speed device on its D+/D− pins (P814/P815), always attached (no VBUS
    /// sensing: the pull-up goes on when the stack enables the bus). Needs USBCLK from PLL2
    /// ([`crate::rcc::Config::pll_1ghz_usb`]).
    pub fn new_fs<I: Interrupt>(
        peri: Peri<'d, USBFS>,
        irq: impl Binding<I, InterruptHandler<USBFS>> + 'd,
        dp: Peri<'d, P814>,
        dm: Peri<'d, P815>,
    ) -> Self {
        Self::fs_inner(peri, irq, dp, dm, None)
    }

    /// [`Self::new_fs`] with VBUS sensing on `vbus` (USB_VBUS): connected only while VBUS is there.
    pub fn new_fs_with_vbus<I: Interrupt>(
        peri: Peri<'d, USBFS>,
        irq: impl Binding<I, InterruptHandler<USBFS>> + 'd,
        dp: Peri<'d, P814>,
        dm: Peri<'d, P815>,
        vbus: Peri<'d, impl VbusPin<USBFS>>,
    ) -> Self {
        Self::fs_inner(peri, irq, dp, dm, Some(vbus_pin(vbus)))
    }

    fn fs_inner<I: Interrupt>(
        peri: Peri<'d, USBFS>,
        irq: impl Binding<I, InterruptHandler<USBFS>> + 'd,
        dp: Peri<'d, P814>,
        dm: Peri<'d, P815>,
        vbus: Option<PeripheralPin<'d>>,
    ) -> Self {
        // P814/P815 to USB_DP/USB_DM (PMR = 1) before USBFS is touched (36.4.4).
        let pins = [
            PeripheralPin::new(dp, PSEL_USB, Drive::Low),
            PeripheralPin::new(dm, PSEL_USB, Drive::Low),
        ];
        Self::new_inner(peri, irq, vbus, Some(pins), Speed::Full)
    }
}

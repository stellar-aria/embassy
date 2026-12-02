//! USBFS (section 36): full speed, 16-bit FIFO port, fixed pipe buffers, USBCLK = 48 MHz.

use embassy_hal_internal::Peri;

use super::driver::{Driver, InterruptHandler, State, common_ops, vbus_pin};
use super::pipes::{PipePlan, Speed};
use super::{Instance, VbusPin, sealed};
use crate::gpio::{Drive, PeripheralPin};
use crate::icu::Event;
use crate::interrupt::typelevel::{Binding, Interrupt};
use crate::pac;
use crate::peripherals::{P814, P815, USBFS};

static STATE: State = State::new();
/// USB_DP / USB_DM on P814 / P815 (PSEL 19).
const PSEL_USB: u8 = 19;

impl sealed::Instance for USBFS {
    const INDEX: u16 = crate::peripheral_index::USBFS;
    /// USBFS_USBI (Table 14.5).
    const EVENT: Event = Event(0x09A);
    const HS: bool = false;

    // MBW = 1: 16-bit FIFO access (36.2.6).
    common_ops!(USBFS, usbfs, true);

    fn state() -> &'static State {
        &STATE
    }

    fn start(_cap: Speed) {
        // 36.3.1: USBCLK, module stop off, SCKE = 1 (read back); then device mode, no pull-down,
        // USBE.
        super::usbfs_clock_on();
        Self::set_device_mode();
        Self::set_usbe(true);
    }

    fn stop() {
        pac::USBFS.syscfg().modify(|w| {
            w.set_dprpu(false);
            w.set_usbe(false);
        });
        super::usbfs_clock_off();
    }

    fn attach() {
        Self::set_dprpu(true);
    }

    fn pipe_buffer(_plan: &PipePlan) {}

    fn read_fifo(buf: &mut [u8]) {
        // 16-bit reads, byte N in [7:0] and N + 1 in [15:8] (BIGEND = 0, Table 36.5); an odd last
        // byte comes in the low half of a last halfword.
        let fifo = pac::USBFS.cfifo();
        let mut chunks = buf.chunks_exact_mut(2);
        for c in &mut chunks {
            c.copy_from_slice(&fifo.read().0.to_le_bytes()); // raw-reg: FIFO data word
        }
        if let [last] = chunks.into_remainder() {
            *last = fifo.read().0 as u8; // raw-reg: FIFO data word
        }
    }

    fn write_fifo(data: &[u8]) {
        // 16-bit writes; an odd last byte as one 8-bit access at the low lane (byte access is
        // allowed with MBW = 1, 36.2.6).
        let r = pac::USBFS;
        let mut chunks = data.chunks_exact(2);
        for c in &mut chunks {
            r.cfifo()
                .write_value(pac::usbfs::regs::Cfifo(u16::from_le_bytes([c[0], c[1]])));
        }
        if let [last] = chunks.remainder() {
            r.cfifol().write_value(pac::usbfs::regs::Cfifol(*last));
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
        // USBCLK must be possible: checked here, not first at Bus::enable.
        #[cfg(not(test))]
        super::usbfs_usbclk_div();
        // P814/P815 to USB_DP/USB_DM (PMR = 1) before USBFS is touched (36.4.4).
        let pins = [
            PeripheralPin::new(dp, PSEL_USB, Drive::Low),
            PeripheralPin::new(dm, PSEL_USB, Drive::Low),
        ];
        Self::new_inner(peri, irq, vbus, Some(pins), Speed::Full)
    }
}

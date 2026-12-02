//! USBHS (section 37): high speed (or full speed), 32-bit FIFO port, PIPEBUF buffer RAM, a PHY
//! clocked from the main oscillator.

use core::sync::atomic::{AtomicBool, Ordering};

use embassy_hal_internal::Peri;

use super::driver::{Driver, InterruptHandler, State, common_ops, vbus_pin};
use super::pipes::{PipePlan, Speed};
use super::{Instance, VbusPin, sealed};
use crate::gpio::PeripheralPin;
use crate::icu::Event;
use crate::interrupt::typelevel::{Binding, Interrupt};
use crate::pac;
use crate::peripherals::USBHS;

static STATE: State = State::new();
static PHY_UP: AtomicBool = AtomicBool::new(false);

/// PL1CTRL1.L1RESPMD = 10: STALL LPM tokens (embassy-usb's bcdUSB 0x0210 with LPM = 0,
/// Table 37.35).
const L1RESPMD_STALL: u8 = 0b10;
/// PHYSET.CLKSEL = 11: 24 MHz reference (37.2.17).
const CLKSEL_24MHZ: u8 = 0b11;
/// MSTPCRB.MSTPB12: USBHS (ch17).
const MSTPB_USBHS: u32 = 1 << 12;
/// CFIFOSEL.MBW codes (37.2.7): 00 8-bit, 10 32-bit.
const MBW_8: u8 = 0b00;
const MBW_32: u8 = 0b10;

/// USBHS options.
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub struct HsConfig {
    /// Negotiate high speed (SYSCFG.HSE = 1); `false` holds the device to full speed.
    pub high_speed: bool,
}

impl Default for HsConfig {
    fn default() -> Self {
        Self { high_speed: true }
    }
}

/// The speed USBHS negotiated at the last bus reset (DVSTCTR0.RHST: 010 full, 011 high, 37.2.3),
/// if it has.
pub fn hs_speed() -> Option<Speed> {
    match pac::USBHS.dvstctr0().read().rhst() {
        0b010 => Some(Speed::Full),
        0b011 => Some(Speed::High),
        _ => None,
    }
}

fn delay_us(us: u32) {
    #[cfg(not(test))]
    cortex_m::asm::delay(crate::rcc::clocks().cpu0.0 / 1_000_000 * us);
    #[cfg(test)]
    let _ = us;
}

impl sealed::Instance for USBHS {
    const INDEX: u16 = crate::peripheral_index::USBHS;
    /// USBHS_USBIR (Table 14.5).
    const EVENT: Event = Event(0x2C3);
    const HS: bool = true;

    common_ops!(USBHS, usbhs, MBW_32);

    fn state() -> &'static State {
        &STATE
    }

    fn start(cap: Speed) {
        crate::shared::modify_mstp(crate::shared::MstpReg::B, |v| v & !MSTPB_USBHS);
        while pac::MSTP.mstpcrb().read().0 & MSTPB_USBHS != 0 {}
        let r = pac::USBHS;
        // Bus wait: ≥ 41 ns per access, BWAIT + 2 PCLKA cycles (37.2.2).
        #[cfg(not(test))]
        {
            let pclka = crate::rcc::clocks().pclka.0 as u64;
            let cycles = (41 * pclka).div_ceil(1_000_000_000);
            r.buswait()
                .write(|w| w.set_bwait(cycles.saturating_sub(2).min(15) as u8));
        }
        // Device mode, high speed if allowed (HSE changes only with DPRPU = 0), no pull-down.
        r.syscfg().write(|w| w.set_hse(cap == Speed::High));
        if !PHY_UP.load(Ordering::Acquire) {
            // PHY start-up (Fig 37.2): 24 MHz reference, 1 µs; power up, 1 ms; PLL out of reset.
            r.physet().write(|w| {
                w.set_clksel(CLKSEL_24MHZ);
                w.set_pllreset(true);
                w.set_dirpd(true);
            });
            delay_us(1);
            r.physet().modify(|w| w.set_dirpd(false));
            delay_us(1000);
            r.physet().modify(|w| w.set_pllreset(false));
            PHY_UP.store(true, Ordering::Release);
        }
        r.lpsts().write(|w| w.set_suspendm(true));
        let mut n = 0u32;
        while !r.pllsta().read().plllock() {
            n += 1;
            assert!(n < 10_000_000, "embassy-ra: USBHS PHY PLL didn't lock");
        }
        r.sofcfg().write(|w| w.set_intl(true));
        r.pl1ctrl1().write(|w| {
            w.set_l1respen(true);
            w.set_l1respmd(L1RESPMD_STALL);
        });
        Self::set_usbe(true);
    }

    fn stop() {
        // The pull-up and USBE off; the PHY stays up (PLLRESET never goes back to 1, 37.2.17).
        pac::USBHS.syscfg().modify(|w| {
            w.set_dprpu(false);
            w.set_cnen(false);
            w.set_usbe(false);
        });
    }

    fn attach() {
        // CNEN, then the D+ pull-up (37.2.1, 37.3.2).
        pac::USBHS.syscfg().modify(|w| w.set_cnen(true));
        Self::set_dprpu(true);
    }

    fn after_reset() {
        pac::USBHS.dcpmaxp().write(|w| w.set_mxps(64));
    }

    fn pipe_buffer(plan: &PipePlan) {
        pac::USBHS.pipebuf().write(|w| {
            w.set_bufsize(plan.bufsize);
            w.set_bufnmb(plan.bufnmb);
        });
    }

    fn read_fifo(buf: &mut [u8]) {
        // 32-bit reads (MBW unchanged through the packet); the last word's surplus bytes dropped.
        let fifo = pac::USBHS.cfifo();
        let mut chunks = buf.chunks_exact_mut(4);
        for c in &mut chunks {
            c.copy_from_slice(&fifo.read().0.to_le_bytes());
        }
        let rest = chunks.into_remainder();
        if !rest.is_empty() {
            let w = fifo.read().0.to_le_bytes();
            rest.copy_from_slice(&w[..rest.len()]);
        }
    }

    fn write_fifo(data: &[u8]) {
        // 32-bit writes; the 1–3 byte tail at 8-bit width (lowering the width mid-packet is allowed,
        // 37.2.8), on CFIFOHH (BIGEND = 0, Tables 37.7/37.8).
        let r = pac::USBHS;
        let mut chunks = data.chunks_exact(4);
        for c in &mut chunks {
            r.cfifo()
                .write_value(pac::usbhs::regs::Cfifo(u32::from_le_bytes([c[0], c[1], c[2], c[3]])));
        }
        let rest = chunks.remainder();
        if !rest.is_empty() {
            r.cfifosel().modify(|w| w.set_mbw(MBW_8));
            for &b in rest {
                r.cfifohh().write_value(pac::usbhs::regs::Cfifohh(b));
            }
        }
    }
}

impl Instance for USBHS {}

impl<'d> Driver<'d, USBHS> {
    /// USBHS as a device (high speed unless `config.high_speed` is false), always attached (no
    /// VBUS sensing). Its D+/D− are dedicated pins; the PHY runs from the main oscillator, which
    /// must be 24 MHz (PHYSET.CLKSEL).
    pub fn new_hs<I: Interrupt>(
        peri: Peri<'d, USBHS>,
        irq: impl Binding<I, InterruptHandler<USBHS>> + 'd,
        config: HsConfig,
    ) -> Self {
        Self::hs_inner(peri, irq, None, config)
    }

    /// [`Self::new_hs`] with VBUS sensing on `vbus` (USBHS_VBUS).
    pub fn new_hs_with_vbus<I: Interrupt>(
        peri: Peri<'d, USBHS>,
        irq: impl Binding<I, InterruptHandler<USBHS>> + 'd,
        vbus: Peri<'d, impl VbusPin<USBHS>>,
        config: HsConfig,
    ) -> Self {
        Self::hs_inner(peri, irq, Some(vbus_pin(vbus)), config)
    }

    fn hs_inner<I: Interrupt>(
        peri: Peri<'d, USBHS>,
        irq: impl Binding<I, InterruptHandler<USBHS>> + 'd,
        vbus: Option<PeripheralPin<'d>>,
        config: HsConfig,
    ) -> Self {
        let cap = if config.high_speed { Speed::High } else { Speed::Full };
        Self::new_inner(peri, irq, vbus, None, cap)
    }
}

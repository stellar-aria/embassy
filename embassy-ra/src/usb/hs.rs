//! USBHS (section 37): high speed (or full speed), 32-bit FIFO port, PIPEBUF buffer RAM, a PHY
//! clocked from the main oscillator.

use core::sync::atomic::{AtomicBool, Ordering};

use embassy_hal_internal::Peri;

use super::driver::{
    CFIFO, CFIFOSEL, DCPMAXP, DVSTCTR0, Driver, InterruptHandler, Regs, SYSCFG, SYSCFG_DPRPU, SYSCFG_USBE, State,
    vbus_pin,
};
use super::pipes::Speed;
use super::{Instance, VbusPin, sealed};
use crate::gpio::PeripheralPin;
use crate::icu::Event;
use crate::interrupt::typelevel::{Binding, Interrupt};
use crate::pac;
use crate::peripherals::USBHS;

static STATE: State = State::new();
static PHY_UP: AtomicBool = AtomicBool::new(false);

// USBHS-only registers (37.2).
#[cfg_attr(test, allow(dead_code))]
const BUSWAIT: usize = 0x002;
const PLLSTA: usize = 0x006;
const SOFCFG: usize = 0x03C;
const PHYSET: usize = 0x03E;
const LPSTS: usize = 0x102;
const PL1CTRL1: usize = 0x144;
// SYSCFG (37.2.1): DRPD 5, DCFM 6, HSE 7, CNEN 8.
const SYSCFG_DRPD: u16 = 1 << 5;
const SYSCFG_DCFM: u16 = 1 << 6;
const SYSCFG_HSE: u16 = 1 << 7;
const SYSCFG_CNEN: u16 = 1 << 8;
// PHYSET (37.2.17): DIRPD 0, PLLRESET 1, CLKSEL 5:4 (11: 24 MHz), HSEB 15.
const PHYSET_DIRPD: u16 = 1 << 0;
const PHYSET_PLLRESET: u16 = 1 << 1;
const PHYSET_CLKSEL_24MHZ: u16 = 0b11 << 4;
// LPSTS.SUSPENDM (37.2.43); PLLSTA.PLLLOCK (37.2.x); SOFCFG.INTL (level interrupt output).
const LPSTS_SUSPENDM: u16 = 1 << 14;
const PLLSTA_PLLLOCK: u16 = 1 << 0;
const SOFCFG_INTL: u16 = 1 << 5;
/// PL1CTRL1: L1RESPEN = 1, L1RESPMD = 10 (STALL LPM tokens: embassy-usb's bcdUSB 0x0210 with
/// LPM = 0, Table 37.35).
const PL1CTRL1_STALL_LPM: u16 = 0b10 << 1 | 1;
/// MSTPCRB.MSTPB12: USBHS (ch17).
const MSTPB_USBHS: u32 = 1 << 12;
/// CFIFOSEL.MBW codes (37.2.7): 00 8-bit, 10 32-bit.
const MBW_8: u16 = 0b00 << 10;
const MBW_32: u16 = 0b10 << 10;
const MBW_MASK: u16 = 0b11 << 10;
/// CFIFOHH: the 8-bit lane with BIGEND = 0 (Tables 37.7/37.8).
const CFIFOHH: usize = CFIFO + 3;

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
    match <USBHS as sealed::Instance>::regs().read(DVSTCTR0) & 0b111 {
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
    const MBW: u16 = MBW_32;
    /// DTLN[11:0] (37.2.x).
    const DTLN_MASK: u16 = 0xFFF;

    fn regs() -> Regs {
        Regs(pac::USBHS.as_ptr() as usize)
    }

    fn state() -> &'static State {
        &STATE
    }

    fn start(cap: Speed) {
        crate::shared::modify_mstp(crate::shared::MstpReg::B, |v| v & !MSTPB_USBHS);
        while pac::MSTP.mstpcrb().read().0 & MSTPB_USBHS != 0 {}
        let r = Self::regs();
        // Bus wait: ≥ 41 ns per access, BWAIT + 2 PCLKA cycles (37.2.2).
        #[cfg(not(test))]
        {
            let pclka = crate::rcc::clocks().pclka.0 as u64;
            let cycles = (41 * pclka).div_ceil(1_000_000_000);
            r.write(BUSWAIT, cycles.saturating_sub(2).min(15) as u16);
        }
        // Device mode, high speed if allowed (HSE changes only with DPRPU = 0), no pull-down.
        let hse = if cap == Speed::High { SYSCFG_HSE } else { 0 };
        r.write(SYSCFG, hse);
        let _ = (SYSCFG_DCFM, SYSCFG_DRPD);
        if !PHY_UP.load(Ordering::Acquire) {
            // PHY start-up (Fig 37.2): 24 MHz reference, 1 µs; power up, 1 ms; PLL out of reset.
            r.write(PHYSET, PHYSET_CLKSEL_24MHZ | PHYSET_PLLRESET | PHYSET_DIRPD);
            delay_us(1);
            r.write(PHYSET, PHYSET_CLKSEL_24MHZ | PHYSET_PLLRESET);
            delay_us(1000);
            r.write(PHYSET, PHYSET_CLKSEL_24MHZ);
            PHY_UP.store(true, Ordering::Release);
        }
        r.write(LPSTS, LPSTS_SUSPENDM);
        let mut n = 0u32;
        while r.read(PLLSTA) & PLLSTA_PLLLOCK == 0 {
            n += 1;
            assert!(n < 10_000_000, "embassy-ra: USBHS PHY PLL didn't lock");
        }
        r.write(SOFCFG, SOFCFG_INTL);
        r.write(PL1CTRL1, PL1CTRL1_STALL_LPM);
        r.modify(SYSCFG, |v| v | SYSCFG_USBE);
    }

    fn stop() {
        // The pull-up and USBE off; the PHY stays up (PLLRESET never goes back to 1, 37.2.17).
        Self::regs().modify(SYSCFG, |v| v & !(SYSCFG_DPRPU | SYSCFG_CNEN | SYSCFG_USBE));
    }

    fn attach() {
        // CNEN, then the D+ pull-up (37.2.1, 37.3.2).
        let r = Self::regs();
        r.modify(SYSCFG, |v| v | SYSCFG_CNEN);
        r.modify(SYSCFG, |v| v | SYSCFG_DPRPU);
    }

    fn after_reset() {
        Self::regs().write(DCPMAXP, 64);
    }

    fn read_fifo(r: Regs, buf: &mut [u8]) {
        // 32-bit reads (MBW unchanged through the packet); the last word's surplus bytes dropped.
        let mut chunks = buf.chunks_exact_mut(4);
        for c in &mut chunks {
            c.copy_from_slice(&r.read32(CFIFO).to_le_bytes());
        }
        let rest = chunks.into_remainder();
        if !rest.is_empty() {
            let w = r.read32(CFIFO).to_le_bytes();
            rest.copy_from_slice(&w[..rest.len()]);
        }
    }

    fn write_fifo(r: Regs, data: &[u8]) {
        // 32-bit writes; the 1–3 byte tail at 8-bit width (lowering the width mid-packet is allowed,
        // 37.2.8), on CFIFOHH (BIGEND = 0, Tables 37.7/37.8).
        let mut chunks = data.chunks_exact(4);
        for c in &mut chunks {
            r.write32(CFIFO, u32::from_le_bytes([c[0], c[1], c[2], c[3]]));
        }
        let rest = chunks.remainder();
        if !rest.is_empty() {
            r.modify(CFIFOSEL, |v| (v & !MBW_MASK) | MBW_8);
            for &b in rest {
                r.write8(CFIFOHH, b);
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

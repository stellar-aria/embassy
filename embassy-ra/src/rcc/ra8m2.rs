//! The RA8M2 clock bring-up sequence (User's Manual r01uh1066ej0130, Table 9.7).
//!
//! Register values are built from their documented bit layouts and written whole through the
//! PAC; the field enums the SVD gives are named by their bit patterns, which reads worse.

use super::{Clocks, Config, VoltageScale};
use crate::pac;
use crate::pac::sysc::regs as sysc_regs;

/// PRCR: key 0xA5 in 15:8, PRC0 (clock generation) and PRC1 (low power, VSCR).
const PRCR_UNLOCK: u16 = 0xA503;
const PRCR_LOCK: u16 = 0xA500;
/// SRAMPRCR: key 0xA5 in 15:8, PR (bit 0) enables writes to SRAMWTSC.
const SRAMPRCR_UNLOCK: u16 = 0xA501;
const SRAMPRCR_LOCK: u16 = 0xA500;
/// MRCFREQ / MREFREQ write keys in 31:24.
const MRCFREQ_KEY: u32 = 0x1E << 24;
const MREFREQ_KEY: u32 = 0xE1 << 24;
/// Read-back polls before giving up on an MRAM frequency write. A write can read back stale for
/// a short while (seen on an EK-RA8M2: the first MREFREQ write after MRCFREQ), so it is polled
/// rather than read once.
const MRAM_FREQ_POLLS: u32 = 100_000;

const CKSEL_MOCO: u8 = 1;

const OSCSF_MOSCSF: u8 = 1 << 3;
const OSCSF_PLLSF: u8 = 1 << 5;

/// MOMCR: MODRV0 (3:1) drive for the crystal frequency; bit 4 must be written 1; MOSEL (6) = 0,
/// a resonator. 24 MHz on the EK-RA8M2 gives 0x1A.
fn momcr(mosc_hz: u32) -> u8 {
    let modrv0: u8 = match mosc_hz {
        0..=8_000_000 => 0,
        8_000_001..=23_999_999 => 3,
        _ => 5,
    };
    (modrv0 << 1) | (1 << 4)
}
/// MOSCWTCR.MSTS: main oscillator stabilization wait.
const MOSCWTCR: u8 = 0x09;

/// MSCR, the Cortex-M85 Memory System Control Register (Arm Cortex-M85 TRM, IMPLEMENTATION
/// DEFINED registers). ICACTIVE (13) and DCACTIVE (12) must be cleared around the voltage change
/// on chip version A (RA8M2 User's Manual, Table 1.1 note).
const MSCR: *mut u32 = 0xE001_E000 as *mut u32; // raw-reg: Arm core register (M85 MSCR), not in the SVD
const MSCR_ICACTIVE: u32 = 1 << 13; // raw-reg: Arm core register (M85 MSCR), not in the SVD
const MSCR_DCACTIVE: u32 = 1 << 12; // raw-reg: Arm core register (M85 MSCR), not in the SVD
/// MCUVER, the chip version register in the device information area (RA8M2 User's Manual,
/// "MCU Version Register"): 1 on chip version A.
const MCUVER: *const u8 = 0x02C1_EC48 as *const u8; // raw-reg: flash-resident chip version, not a register

const OSCSF_PLL2SF: u8 = 1 << 6;
/// Polls before an oscillator, PLL or clock-switch wait gives up. Far longer than any
/// stabilization time even at MOCO speed; reaching it means the hardware refused the setting.
const CLOCK_POLLS: u32 = 50_000_000;

/// Spin until `done`, or panic naming `what` after `CLOCK_POLLS` tries.
fn wait_for(what: &str, mut done: impl FnMut() -> bool) {
    if !(0..CLOCK_POLLS).any(|_| done()) {
        panic!("clock bring-up timed out waiting for {}", what);
    }
}

fn mhz_ceil(hz: u32) -> u32 {
    hz.div_ceil(1_000_000)
}

/// Write VSCR and wait for VSCMTSF to clear without any TCM access: the M85 must not touch its
/// TCMs during the transition (User's Manual, operating power control, VSCR), and an
/// application may keep its stack in DTCM. So the write and the poll are one register-only
/// `asm!` block with interrupts masked (PRIMASK restored after). NMI and faults can still
/// stack; nothing here can prevent that. This function must not be linked into ITCM.
#[inline(never)]
unsafe fn set_vscr_without_tcm(vscr: *mut u8, value: u8) {
    unsafe {
        core::arch::asm!(
            "mrs {pm}, primask",
            "cpsid i",
            "dsb",
            "isb",
            "strb {v}, [{p}]",
            "dsb",
            "2:",
            "ldrb {t}, [{p}]",
            "tst {t}, #0x10", // VSCMTSF
            "bne 2b",
            "msr primask, {pm}",
            p = in(reg) vscr,
            v = in(reg) value as u32,
            pm = out(reg) _,
            t = out(reg) _,
            options(nostack),
        );
    }
}

pub(crate) fn apply(config: &Config, clocks: &Clocks) {
    let sysc = pac::SYSC;

    // 1. Unlock the clock and power registers.
    sysc.prcr_s().write_value(sysc_regs::PrcrS(PRCR_UNLOCK));

    // 2. Fall back to MOCO, so PLL1 and MOSC can be stopped and reprogrammed whatever the last
    //    program left running.
    if sysc.mococr().read().0 & 1 != 0 {
        // A previous program stopped MOCO: start it and wait tMOCOWT (3.5 µs, Table 62.x) before
        // switching to it. 4 000 cycles is at least 3.5 µs at any CPU clock up to 1 GHz.
        sysc.mococr().write_value(sysc_regs::Mococr(0));
        cortex_m::asm::delay(4_000);
    }
    if sysc.sckscr().read().0 != CKSEL_MOCO {
        sysc.sckscr().write_value(sysc_regs::Sckscr(CKSEL_MOCO));
        wait_for("the switch to MOCO", || sysc.sckscr().read().0 == CKSEL_MOCO);
    }
    if sysc.pllcr().read().0 & 1 == 0 {
        sysc.pllcr().write_value(sysc_regs::Pllcr(1));
        wait_for("PLL1 to stop", || sysc.oscsf().read().0 & OSCSF_PLLSF == 0);
    }

    // 3. Main oscillator. A MOSC that is already running and stable with the wanted settings is
    //    kept: something else (PLL2, for USB) may be running from it, and MOSTP = 1 is
    //    prohibited while PLL2 uses MOSC or while MOSC is still stabilizing (MOSCCR description).
    if let Some(mosc) = config.mosc {
        let running = sysc.mosccr().read().0 & 1 == 0;
        let settings_match = sysc.momcr().read().0 == momcr(mosc.0) && sysc.moscwtcr().read().0 == MOSCWTCR;
        if running {
            wait_for("MOSC to stabilize", || sysc.oscsf().read().0 & OSCSF_MOSCSF != 0);
        }
        if !(running && settings_match) {
            if running {
                // MOMCR and MOSCWTCR may only change while MOSC is stopped; a PLL2 fed from MOSC
                // has to stop first.
                let pll2_on_mosc = sysc.pll2cr().read().0 & 1 == 0 && sysc.pll2ccr().read().0 & (1 << 4) == 0;
                if pll2_on_mosc {
                    sysc.pll2cr().write_value(sysc_regs::Pll2cr(1));
                    wait_for("PLL2 to stop", || sysc.oscsf().read().0 & OSCSF_PLL2SF == 0);
                }
                sysc.mosccr().write_value(sysc_regs::Mosccr(1));
                wait_for("MOSCCR write", || sysc.mosccr().read().0 & 1 == 1);
                wait_for("MOSC to stop", || sysc.oscsf().read().0 & OSCSF_MOSCSF == 0);
            }
            sysc.momcr().write_value(sysc_regs::Momcr(momcr(mosc.0)));
            sysc.moscwtcr().write_value(sysc_regs::Moscwtcr(MOSCWTCR));
            sysc.mosccr().write_value(sysc_regs::Mosccr(0));
            wait_for("MOSCCR write", || sysc.mosccr().read().0 & 1 == 0);
            wait_for("MOSC to stabilize", || sysc.oscsf().read().0 & OSCSF_MOSCSF != 0);
        }
    }

    // 4. Memory waits for the target clocks: SRAM wait above ICLK 125 MHz, MRAM frequencies.
    let sram = pac::SRAM;
    let wten = (clocks.iclk.0 > 125_000_000) as u8;
    sram.sramprcr_s()
        .write_value(pac::sram::regs::SramprcrS(SRAMPRCR_UNLOCK));
    sram.sramwtsc().write_value(pac::sram::regs::Sramwtsc(wten));
    let got = sram.sramwtsc().read().0 & 1;
    sram.sramprcr_s().write_value(pac::sram::regs::SramprcrS(SRAMPRCR_LOCK));
    assert!(got == wten, "SRAMWTSC did not take the wait setting");

    let mram = pac::MRAM;
    let mrc = mhz_ceil(clocks.mriclk.0);
    let mre = mhz_ceil(clocks.mrpclk.0);
    mram.mrcfreq().write_value(pac::mram::regs::Mrcfreq(MRCFREQ_KEY | mrc));
    mram.mrefreq().write_value(pac::mram::regs::Mrefreq(MREFREQ_KEY | mre));
    let settled = (0..MRAM_FREQ_POLLS)
        .any(|_| mram.mrcfreq().read().0 & 0xFFFF == mrc && mram.mrefreq().read().0 & 0xFFFF == mre);
    assert!(settled, "MRCFREQ/MREFREQ did not take the MRAM frequencies");

    // 5. Voltage. No cache or TCM access by the M85 during the transition: the caches are off
    //    from here until the switch is done, and on chip version A so are MSCR's
    //    ICACTIVE/DCACTIVE.
    let icache_was_on = crate::cache::icache_enabled();
    let dcache_was_on = crate::cache::dcache_enabled();
    crate::cache::disable_dcache();
    crate::cache::disable_icache();
    // Safety: MCUVER is a read-only byte in the device information area.
    let version_a = unsafe { MCUVER.read_volatile() } == 1; // raw-reg: flash-resident chip version, not a register
    let mscr_saved = if version_a {
        // Safety: MSCR is a CM85 system register; only the two ACTIVE bits are changed.
        unsafe {
            let v = MSCR.read_volatile(); // raw-reg: Arm core register (M85 MSCR), not in the SVD
            MSCR.write_volatile(v & !(MSCR_ICACTIVE | MSCR_DCACTIVE)); // raw-reg: Arm core register (M85 MSCR), not in the SVD
            cortex_m::asm::dsb();
            cortex_m::asm::isb();
            Some(v)
        }
    } else {
        None
    };

    let vscm: u8 = match config.voltage {
        VoltageScale::Vscr1 => 1,
        VoltageScale::Vscr2 => 2,
    };
    if sysc.vscr().read().0 & 0x07 != vscm {
        // Safety: VSCR is SYSC's byte register at 0x014; PRCR is unlocked above.
        unsafe { set_vscr_without_tcm(sysc.vscr().as_ptr() as *mut u8, vscm) };
    }

    // 6. PLL1, from the main oscillator (PLSRCSEL = 0).
    if let Some(pll) = config.pll1 {
        let pllccr = ((pll.mul as u32 - 1) << 8) | ((pll.frac.bits() as u32) << 6) | pll.div.bits() as u32;
        sysc.pllccr().write_value(sysc_regs::Pllccr(pllccr));
        let pllccr2 = pll.p.bits() as u16 | (pll.q.bits() as u16) << 4 | (pll.r.bits() as u16) << 8;
        sysc.pllccr2().write_value(sysc_regs::Pllccr2(pllccr2));
        sysc.pllcr().write_value(sysc_regs::Pllcr(0));
        wait_for("PLL1 to lock", || sysc.oscsf().read().0 & OSCSF_PLLSF != 0);
    }

    // 6b. PLL2, from the main oscillator (PL2SRCSEL = 0): kept if already running as configured
    //     (its registers may only change while it's stopped, 9.2.9–9.2.10).
    if let Some(pll) = config.pll2 {
        let ccr = ((pll.mul as u32 - 1) << 8) | ((pll.frac.bits() as u32) << 6) | pll.div.bits() as u32;
        let ccr2 = pll.p.bits() as u16 | (pll.q.bits() as u16) << 4 | (pll.r.bits() as u16) << 8;
        let running = sysc.pll2cr().read().0 & 1 == 0;
        let same = sysc.pll2ccr().read().0 == ccr && sysc.pll2ccr2().read().0 == ccr2;
        if !(running && same) {
            if running {
                sysc.pll2cr().write_value(sysc_regs::Pll2cr(1));
                wait_for("PLL2 to stop", || sysc.oscsf().read().0 & OSCSF_PLL2SF == 0);
            }
            sysc.pll2ccr().write_value(sysc_regs::Pll2ccr(ccr));
            sysc.pll2ccr2().write_value(sysc_regs::Pll2ccr2(ccr2));
            sysc.pll2cr().write_value(sysc_regs::Pll2cr(0));
        }
        wait_for("PLL2 to lock", || sysc.oscsf().read().0 & OSCSF_PLL2SF != 0);
    }

    // 7. Dividers. SCKDIVCR2 bits 11:8 must equal MRICK (15:12).
    //    A divider write that would break the ratio rules against the other register's current
    //    values is ignored in part (seen on an EK-RA8M2: ICK and PCKE kept /8 when going to /4
    //    with CPUCK1 still /8). So start from all /1, still on MOCO, then write SCKDIVCR and
    //    SCKDIVCR2 in that order, as from reset, and check both.
    sysc.sckdivcr2().write_value(sysc_regs::Sckdivcr2(0));
    sysc.sckdivcr().write_value(sysc_regs::Sckdivcr(0));
    let d = &config.div;
    let sckdivcr = d.pclkd.bits() as u32
        | (d.pclkc.bits() as u32) << 4
        | (d.pclkb.bits() as u32) << 8
        | (d.pclka.bits() as u32) << 12
        | (d.bclk.bits() as u32) << 16
        | (d.pclke.bits() as u32) << 20
        | (d.iclk.bits() as u32) << 24
        | (d.mrpclk.bits() as u32) << 28;
    sysc.sckdivcr().write_value(sysc_regs::Sckdivcr(sckdivcr));
    let mrick = d.mriclk.bits() as u16;
    let sckdivcr2 = d.cpu0.bits() as u16 | (d.cpu1.bits() as u16) << 4 | mrick << 8 | mrick << 12;
    sysc.sckdivcr2().write_value(sysc_regs::Sckdivcr2(sckdivcr2));
    assert!(
        sysc.sckdivcr().read().0 == sckdivcr && sysc.sckdivcr2().read().0 == sckdivcr2,
        "SCKDIVCR/SCKDIVCR2 did not take the dividers"
    );

    // 8. Switch, then wait 30 µs for the new clock to settle.
    sysc.sckscr().write_value(sysc_regs::Sckscr(config.sys.bits()));
    wait_for("the system clock switch", || {
        sysc.sckscr().read().0 == config.sys.bits()
    });
    cortex_m::asm::delay(30 * mhz_ceil(clocks.cpu0.0));

    // 9. Lock, then put the caches back as they were: cache policy belongs to the application
    //    (and to the DMA drivers that need coherence), not to clock bring-up.
    sysc.prcr_s().write_value(sysc_regs::PrcrS(PRCR_LOCK));
    if let Some(v) = mscr_saved {
        // Safety: restores the MSCR value read above.
        unsafe {
            MSCR.write_volatile(v); // raw-reg: Arm core register (M85 MSCR), not in the SVD
            cortex_m::asm::dsb();
            cortex_m::asm::isb();
        }
    }
    if icache_was_on {
        crate::cache::enable_icache();
    }
    if dcache_was_on {
        crate::cache::enable_dcache();
    }
}

// GTCLKCR.BPEN (User's Manual 22.2.47): the GPT core clock is PCLKD through the synchronous path.
// It is common to every GPT channel and may only change while GPT0 is module-stopped, so the
// primary sets it here, before any time driver starts a channel.
const MSTPE31: u32 = 1 << 31;

pub(crate) fn gpt_sync_clock() {
    let gtclkcr = pac::GPT_GTCLK.gtclkcr();
    if gtclkcr.read().bpen() {
        return;
    }
    assert!(
        pac::MSTP.mstpcre().read().0 & MSTPE31 != 0,
        "GTCLKCR can't change: GPT320 is already running"
    );
    gtclkcr.write(|w| w.set_bpen(true));
}

// OCTACKCR (9.2.45): OCTACKSEL 3:0, OCTACKSREQ 6, OCTACKSRDY 7. OCTACKDIVCR (9.2.40): OCTACKDIV 3:0.
const OCTACKCR_SREQ: u8 = 1 << 6;
const OCTACKCR_SRDY: u8 = 1 << 7;
/// MSTPCRB.MSTPB16/17: OSPI0/DOTF0 and OSPI1/DOTF1 (ch17).
const MSTPB_OSPI: u32 = (1 << 16) | (1 << 17);

/// Switch OCTACLK to source `sel` (OCTACKSEL code) divided by `div` (OCTACKDIV code), by the
/// procedure under 9.2.45: both OSPI units module-stopped first when leaving a 1/n setting
/// (n ≠ 1), then the OCTACKSREQ / OCTACKSRDY handshake. Returns the MSTPB16/17 bits as they were
/// (the caller restores them once the clock is stable, ch17 note 3).
pub(crate) fn set_octaclk(sel: u8, div: u8) -> u32 {
    let sysc = pac::SYSC;
    crate::shared::with_register_lock(|| {
        let mstp = pac::MSTP.mstpcrb().read().0 & MSTPB_OSPI;
        if sysc.octackdivcr().read().0 & 0xF != 0 {
            pac::MSTP.mstpcrb().modify(|v| v.0 |= MSTPB_OSPI);
            wait_for("OSPI module stop", || {
                pac::MSTP.mstpcrb().read().0 & MSTPB_OSPI == MSTPB_OSPI
            });
        }
        sysc.prcr_s().write_value(sysc_regs::PrcrS(PRCR_UNLOCK));
        let cr = sysc.octackcr().read().0 & 0xF;
        sysc.octackcr().write_value(sysc_regs::Octackcr(cr | OCTACKCR_SREQ));
        wait_for("OCTACLK switch ready", || sysc.octackcr().read().0 & OCTACKCR_SRDY != 0);
        sysc.octackdivcr().write_value(sysc_regs::Octackdivcr(div & 0xF));
        sysc.octackcr()
            .write_value(sysc_regs::Octackcr((sel & 0xF) | OCTACKCR_SREQ));
        sysc.octackcr().write_value(sysc_regs::Octackcr(sel & 0xF));
        wait_for("OCTACLK switch done", || sysc.octackcr().read().0 & OCTACKCR_SRDY == 0);
        sysc.prcr_s().write_value(sysc_regs::PrcrS(PRCR_LOCK));
        mstp
    })
}

// USBCKCR (9.2.44): USBCKSEL 3:0, USBCKSREQ 6, USBCKSRDY 7. USBCKDIVCR: USBCKDIV 3:0.
const USBCKCR_SREQ: u8 = 1 << 6;
const USBCKCR_SRDY: u8 = 1 << 7;
/// MSTPCRB.MSTPB11/12: USBFS and USBHS (ch17).
const MSTPB_USB: u32 = (1 << 11) | (1 << 12);

/// MSTPCRB.MSTPB12: USBHS.
const MSTPB_USBHS: u32 = 1 << 12;

/// Switch USBCLK to source `sel` (USBCKSEL code) divided by `div` (USBCKDIV code), by the
/// procedure in 9.2.44: both USB modules stopped first when leaving a 1/n setting (n ≠ 1), then
/// the USBCKSREQ / USBCKSRDY handshake. Returns MSTPB11/12 as they were.
///
/// Does nothing if USBCLK already is `sel` / `div`. A real switch away from 1/n would module-stop
/// USBHS, so it panics while USBHS runs.
pub(crate) fn set_usbclk(sel: u8, div: u8) -> u32 {
    let sysc = pac::SYSC;
    crate::shared::with_register_lock(|| {
        let mstp = pac::MSTP.mstpcrb().read().0 & MSTPB_USB;
        let cur_sel = sysc.usbckcr().read().0 & 0xF;
        let cur_div = sysc.usbckdivcr().read().0 & 0xF;
        if cur_sel == sel & 0xF && cur_div == div & 0xF {
            return mstp;
        }
        if cur_div != 0 {
            assert!(
                mstp & MSTPB_USBHS != 0,
                "embassy-ra: USBCLK can't change while USBHS runs (the switch stops both USB modules, 9.2.44)"
            );
            pac::MSTP.mstpcrb().modify(|v| v.0 |= MSTPB_USB);
            wait_for("USB module stop", || {
                pac::MSTP.mstpcrb().read().0 & MSTPB_USB == MSTPB_USB
            });
            // Two USBCLK cycles after the module stop (9.2.44 step 1).
            cortex_m::asm::delay(1000);
        }
        sysc.prcr_s().write_value(sysc_regs::PrcrS(PRCR_UNLOCK));
        let cr = sysc.usbckcr().read().0 & 0xF;
        sysc.usbckcr().write_value(sysc_regs::Usbckcr(cr | USBCKCR_SREQ));
        wait_for("USBCLK switch ready", || sysc.usbckcr().read().0 & USBCKCR_SRDY != 0);
        sysc.usbckdivcr().write_value(sysc_regs::Usbckdivcr(div & 0xF));
        sysc.usbckcr()
            .write_value(sysc_regs::Usbckcr((sel & 0xF) | USBCKCR_SREQ));
        sysc.usbckcr().write_value(sysc_regs::Usbckcr(sel & 0xF));
        wait_for("USBCLK switch done", || sysc.usbckcr().read().0 & USBCKCR_SRDY == 0);
        sysc.prcr_s().write_value(sysc_regs::PrcrS(PRCR_LOCK));
        mstp
    })
}

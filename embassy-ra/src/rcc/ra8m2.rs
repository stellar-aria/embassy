//! The RA8M2 clock bring-up sequence (User's Manual r01uh1066ej0130, Table 9.7).
//!
//! Register values come from `values.rs` (pure, host-tested) and the PAC's fields.

use super::values::{
    BclkaState, bclka_park, bclka_target, momcr, mrcfreq, mrefreq, pll2ccr, pll2ccr2, pllccr, pllccr2, prcr, sckdivcr,
    sckdivcr2, sramprcr,
};
use super::{Clocks, Config, VoltageScale};
use crate::pac;
use crate::pac::mstp::regs::Mstpcrb;
use crate::shared::{Module, module_stopped, set_module_stop_locked};
/// Read-back polls before giving up on an MRAM frequency write. A write can read back stale for
/// a short while (seen on an EK-RA8M2: the first MREFREQ write after MRCFREQ), so it is polled
/// rather than read once.
const MRAM_FREQ_POLLS: u32 = 100_000;

/// SCKSCR.CKSEL code for MOCO.
const CKSEL_MOCO: u8 = 0b001;
/// MOSCWTCR.MSTS: main oscillator stabilization wait.
const MOSCWTCR_MSTS: u8 = 0b1001;

/// MSCR, the Cortex-M85 Memory System Control Register (Arm Cortex-M85 TRM, IMPLEMENTATION
/// DEFINED registers). ICACTIVE (13) and DCACTIVE (12) must be cleared around the voltage change
/// on chip version A (RA8M2 User's Manual, Table 1.1 note).
const MSCR: *mut u32 = 0xE001_E000 as *mut u32; // raw-reg: Arm core register (M85 MSCR), not in the SVD
const MSCR_ICACTIVE: u32 = 1 << 13; // raw-reg: Arm core register (M85 MSCR), not in the SVD
const MSCR_DCACTIVE: u32 = 1 << 12; // raw-reg: Arm core register (M85 MSCR), not in the SVD
/// MCUVER, the chip version register in the device information area (RA8M2 User's Manual,
/// "MCU Version Register"): 1 on chip version A.
const MCUVER: *const u8 = 0x02C1_EC48 as *const u8; // raw-reg: flash-resident chip version, not a register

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

/// BCLKA's state now.
fn bclka_live() -> BclkaState {
    let sysc = pac::SYSC;
    BclkaState {
        sel: sysc.bckacr().read().bckacksel(),
        div: sysc.bckadivcr().read().bckackdiv(),
        ebckasel: sysc.bckcr().read().ebckasel(),
    }
}

/// Move BCLKA from `live` to `target` by the clock selection switching procedure (9.2.62). The
/// SDRAM mustn't be live (the switch stops SDCLK); PRCR must be open.
fn switch_bclka(live: BclkaState, target: BclkaState) {
    let sysc = pac::SYSC;
    assert!(
        crate::sdram::may_change_sdclk(),
        "embassy-ra: BCLKA can't change while the SDRAM is live (the switch stops SDCLK, 9.2.62)"
    );
    let leaving_1n = live.div != 0;
    // 1. Clock outputs off when leaving a 1/n setting.
    if leaving_1n {
        sysc.sdckocr().write(|_| {});
        sysc.ebckocr().write(|_| {});
    }
    // 2, 3. Request, wait until ready (no BCLKA output meanwhile).
    sysc.bckacr().modify(|w| w.set_bckacksreq(true));
    wait_for("the BCLKA switch", || sysc.bckacr().read().bckacksrdy());
    // 4. Back to BCLK when leaving a 1/n setting.
    if leaving_1n {
        sysc.bckcr().modify(|w| w.set_ebckasel(false));
    }
    // 5. The new setting (BCKACKSREQ still 1); BCKCR.BCLKDIV 0.
    sysc.bckcr().write(|w| w.set_ebckasel(target.ebckasel));
    sysc.bckadivcr().write(|w| w.set_bckackdiv(target.div));
    sysc.bckacr().write(|w| {
        w.set_bckacksel(target.sel);
        w.set_bckacksreq(true);
    });
    // 6, 7. Request off; BCLKA runs once SRDY reads 0.
    sysc.bckacr().write(|w| w.set_bckacksel(target.sel));
    wait_for("the BCLKA switch", || !sysc.bckacr().read().bckacksrdy());
}

pub(crate) fn apply(config: &Config, clocks: &Clocks) {
    let sysc = pac::SYSC;

    // 0. An SDRAM a previous program left live (a bootloader, a warm restart) would lose SDCLK
    //    below, mid-refresh. It can't be adopted (its controller registers are write-once per
    //    reset, 15.3.17–15.3.21), so stop it cleanly first: access, refresh and SDCLK off.
    if !crate::sdram::may_change_sdclk() {
        crate::sdram::stop_left_running();
    }

    // 1. Unlock the clock and power registers.
    sysc.prcr_s().write_value(prcr(true));

    // 1b. BCLKA off any PLL before the PLLs and MOSC may stop (9.2.62: its source mustn't stop
    //     unless it's MOCO).
    if let Some(park) = bclka_park(bclka_live()) {
        switch_bclka(bclka_live(), park);
    }

    // 2. Fall back to MOCO, so PLL1 and MOSC can be stopped and reprogrammed whatever the last
    //    program left running.
    if sysc.mococr().read().mcstp() {
        // A previous program stopped MOCO: start it and wait tMOCOWT (3.5 µs, Table 62.x) before
        // switching to it. 4 000 cycles is at least 3.5 µs at any CPU clock up to 1 GHz.
        sysc.mococr().write(|w| w.set_mcstp(false));
        cortex_m::asm::delay(4_000);
    }
    if sysc.sckscr().read().cksel() != CKSEL_MOCO {
        sysc.sckscr().write(|w| w.set_cksel(CKSEL_MOCO));
        wait_for("the switch to MOCO", || sysc.sckscr().read().cksel() == CKSEL_MOCO);
    }
    if !sysc.pllcr().read().pllstp() {
        sysc.pllcr().write(|w| w.set_pllstp(true));
        wait_for("PLL1 to stop", || !sysc.oscsf().read().pllsf());
    }

    // 3. Main oscillator. A MOSC that is already running and stable with the wanted settings is
    //    kept: something else (PLL2, for USB) may be running from it, and MOSTP = 1 is
    //    prohibited while PLL2 uses MOSC or while MOSC is still stabilizing (MOSCCR description).
    if let Some(mosc) = config.mosc {
        let running = !sysc.mosccr().read().mostp();
        let settings_match = sysc.momcr().read() == momcr(mosc.0) && sysc.moscwtcr().read().msts() == MOSCWTCR_MSTS;
        if running {
            wait_for("MOSC to stabilize", || sysc.oscsf().read().moscsf());
        }
        if !(running && settings_match) {
            if running {
                // MOMCR and MOSCWTCR may only change while MOSC is stopped; a PLL2 fed from MOSC
                // has to stop first.
                let pll2_on_mosc = !sysc.pll2cr().read().pll2stp() && !sysc.pll2ccr().read().pl2srcsel();
                if pll2_on_mosc {
                    sysc.pll2cr().write(|w| w.set_pll2stp(true));
                    wait_for("PLL2 to stop", || !sysc.oscsf().read().pll2sf());
                }
                sysc.mosccr().write(|w| w.set_mostp(true));
                wait_for("MOSCCR write", || sysc.mosccr().read().mostp());
                wait_for("MOSC to stop", || !sysc.oscsf().read().moscsf());
            }
            sysc.momcr().write_value(momcr(mosc.0));
            sysc.moscwtcr().write(|w| w.set_msts(MOSCWTCR_MSTS));
            sysc.mosccr().write(|w| w.set_mostp(false));
            wait_for("MOSCCR write", || !sysc.mosccr().read().mostp());
            wait_for("MOSC to stabilize", || sysc.oscsf().read().moscsf());
        }
    }

    // 4. Memory waits for the target clocks: SRAM wait above ICLK 125 MHz, MRAM frequencies.
    let sram = pac::SRAM;
    let wten = clocks.iclk.0 > 125_000_000;
    sram.sramprcr_s().write_value(sramprcr(true));
    sram.sramwtsc().write(|w| w.set_wten(wten));
    let got = sram.sramwtsc().read().wten();
    sram.sramprcr_s().write_value(sramprcr(false));
    assert!(got == wten, "SRAMWTSC did not take the wait setting");

    let mram = pac::MRAM;
    let mrc = mhz_ceil(clocks.mriclk.0);
    let mre = mhz_ceil(clocks.mrpclk.0);
    mram.mrcfreq().write_value(mrcfreq(mrc));
    mram.mrefreq().write_value(mrefreq(mre));
    let settled = (0..MRAM_FREQ_POLLS)
        .any(|_| mram.mrcfreq().read().mrcmhz() as u32 == mrc && mram.mrefreq().read().mremhz() as u32 == mre);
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
    if sysc.vscr().read().vscm() != vscm {
        // Safety: VSCR is SYSC's byte register at 0x014; PRCR is unlocked above.
        unsafe { set_vscr_without_tcm(sysc.vscr().as_ptr() as *mut u8, vscm) }; // raw-reg: the no-TCM asm block needs the address
    }

    // 6. PLL1, from the main oscillator (PLSRCSEL = 0).
    if let Some(pll) = config.pll1 {
        sysc.pllccr().write_value(pllccr(&pll));
        sysc.pllccr2().write_value(pllccr2(&pll));
        sysc.pllcr().write(|w| w.set_pllstp(false));
        wait_for("PLL1 to lock", || sysc.oscsf().read().pllsf());
    }

    // 6b. PLL2, from the main oscillator (PL2SRCSEL = 0): kept if already running as configured
    //     (its registers may only change while it's stopped, 9.2.9–9.2.10).
    if let Some(pll) = config.pll2 {
        let (ccr, ccr2) = (pll2ccr(&pll), pll2ccr2(&pll));
        let running = !sysc.pll2cr().read().pll2stp();
        let same = sysc.pll2ccr().read() == ccr && sysc.pll2ccr2().read() == ccr2;
        if !(running && same) {
            if running {
                sysc.pll2cr().write(|w| w.set_pll2stp(true));
                wait_for("PLL2 to stop", || !sysc.oscsf().read().pll2sf());
            }
            sysc.pll2ccr().write_value(ccr);
            sysc.pll2ccr2().write_value(ccr2);
            sysc.pll2cr().write(|w| w.set_pll2stp(false));
        }
        wait_for("PLL2 to lock", || sysc.oscsf().read().pll2sf());
    }

    // 6c. BCLKA (9.2.62): the configured setting, or SDCLK back on BCLK when there's none.
    let live = bclka_live();
    let target = bclka_target(config.bclka, live);
    if live != target {
        switch_bclka(live, target);
    }

    // 7. Dividers. SCKDIVCR2 bits 11:8 must equal MRICK (15:12).
    //    A divider write that would break the ratio rules against the other register's current
    //    values is ignored in part (seen on an EK-RA8M2: ICK and PCKE kept /8 when going to /4
    //    with CPUCK1 still /8). So start from all /1, still on MOCO, then write SCKDIVCR and
    //    SCKDIVCR2 in that order, as from reset, and check both.
    sysc.sckdivcr2().write(|_| {});
    sysc.sckdivcr().write(|_| {});
    let (div1, div2) = (sckdivcr(&config.div), sckdivcr2(&config.div));
    sysc.sckdivcr().write_value(div1);
    sysc.sckdivcr2().write_value(div2);
    assert!(
        sysc.sckdivcr().read() == div1 && sysc.sckdivcr2().read() == div2,
        "SCKDIVCR/SCKDIVCR2 did not take the dividers"
    );

    // 8. Switch, then wait 30 µs for the new clock to settle.
    sysc.sckscr().write(|w| w.set_cksel(config.sys.bits()));
    wait_for("the system clock switch", || {
        sysc.sckscr().read().cksel() == config.sys.bits()
    });
    cortex_m::asm::delay(30 * mhz_ceil(clocks.cpu0.0));

    // 9. Lock, then put the caches back as they were: cache policy belongs to the application
    //    (and to the DMA drivers that need coherence), not to clock bring-up.
    sysc.prcr_s().write_value(prcr(false));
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
pub(crate) fn gpt_sync_clock() {
    let gtclkcr = pac::GPT_GTCLK.gtclkcr();
    if gtclkcr.read().bpen() {
        return;
    }
    assert!(
        module_stopped(Module::Gpt320),
        "GTCLKCR can't change: GPT320 is already running"
    );
    gtclkcr.write(|w| w.set_bpen(true));
}

/// Switch a peripheral clock by the procedure under 9.2.44 / 9.2.45, with the cross-core
/// register lock held by the caller: the modules it feeds module-stopped first when leaving a 1/n
/// setting (n ≠ 1, `stop_first`), `settle` CPU cycles, then the request / ready handshake (`sreq`
/// sets or clears CKSREQ, `srdy` reads CKSRDY, `sel` writes CKSEL, `div` writes the divider).
#[allow(clippy::too_many_arguments)]
fn switch_clock_locked(
    what: &str,
    stop_first: bool,
    modules: &[Module],
    settle: u32,
    sreq: impl Fn(bool),
    srdy: impl Fn() -> bool,
    sel: impl Fn(),
    div: impl Fn(),
) {
    if stop_first {
        for &m in modules {
            set_module_stop_locked(m, true);
        }
        cortex_m::asm::delay(settle);
    }
    let sysc = pac::SYSC;
    sysc.prcr_s().write_value(prcr(true));
    sreq(true);
    wait_for(what, &srdy);
    div();
    sel();
    sreq(false);
    wait_for(what, || !srdy());
    sysc.prcr_s().write_value(prcr(false));
}

/// Switch OCTACLK to source `sel` (OCTACKSEL code) divided by `div` (OCTACKDIV code), by the
/// procedure under 9.2.45: both OSPI units module-stopped first when leaving a 1/n setting
/// (n ≠ 1), then the OCTACKSREQ / OCTACKSRDY handshake. Returns MSTPCRB as it was (the caller
/// restores OSPI1's bit once the clock is stable, ch17 note 3). All under the register lock.
pub(crate) fn set_octaclk(sel: u8, div: u8) -> Mstpcrb {
    let sysc = pac::SYSC;
    crate::shared::with_register_lock(|| {
        let before = pac::MSTP.mstpcrb().read();
        switch_clock_locked(
            "OCTACLK switch",
            sysc.octackdivcr().read().octackdiv() != 0,
            &[Module::Ospi0, Module::Ospi1],
            0,
            |on| sysc.octackcr().modify(|w| w.set_octacksreq(on)),
            || sysc.octackcr().read().octacksrdy(),
            || sysc.octackcr().modify(|w| w.set_octacksel(sel)),
            || sysc.octackdivcr().write(|w| w.set_octackdiv(div)),
        );
        before
    })
}

/// Switch USBCLK to source `sel` (USBCKSEL code) divided by `div` (USBCKDIV code), by the
/// procedure in 9.2.44: both USB modules stopped first when leaving a 1/n setting (n ≠ 1), then
/// the USBCKSREQ / USBCKSRDY handshake, with two USBCLK cycles after the module stop (step 1).
/// Returns MSTPCRB as it was. All under the register lock.
///
/// Does nothing if USBCLK already is `sel` / `div`. A real switch away from 1/n would module-stop
/// USBHS, so it panics while USBHS runs.
pub(crate) fn set_usbclk(sel: u8, div: u8) -> Mstpcrb {
    let sysc = pac::SYSC;
    crate::shared::with_register_lock(|| {
        let before = pac::MSTP.mstpcrb().read();
        if sysc.usbckcr().read().usbcksel() == sel && sysc.usbckdivcr().read().usbckdiv() == div {
            return before;
        }
        let stop_first = sysc.usbckdivcr().read().usbckdiv() != 0;
        if stop_first {
            assert!(
                before.mstpb12(),
                "embassy-ra: USBCLK can't change while USBHS runs (the switch stops both USB modules, 9.2.44)"
            );
        }
        switch_clock_locked(
            "USBCLK switch",
            stop_first,
            &[Module::Usbfs, Module::Usbhs],
            // Two USBCLK cycles after the module stop (9.2.44 step 1).
            1000,
            |on| sysc.usbckcr().modify(|w| w.set_usbcksreq(on)),
            || sysc.usbckcr().read().usbcksrdy(),
            || sysc.usbckcr().modify(|w| w.set_usbcksel(sel)),
            || sysc.usbckdivcr().write(|w| w.set_usbckdiv(div)),
        );
        before
    })
}

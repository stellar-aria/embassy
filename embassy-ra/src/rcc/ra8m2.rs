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
const VSCR_VSCMTSF: u8 = 1 << 4;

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
const MSCR: *mut u32 = 0xE001_E000 as *mut u32;
const MSCR_ICACTIVE: u32 = 1 << 13;
const MSCR_DCACTIVE: u32 = 1 << 12;
/// MCUVER, the chip version register in the device information area (RA8M2 User's Manual,
/// "MCU Version Register"): 1 on chip version A.
const MCUVER: *const u8 = 0x02C1_EC48 as *const u8;

fn mhz_ceil(hz: u32) -> u32 {
    hz.div_ceil(1_000_000)
}

pub(crate) fn apply(config: &Config, clocks: &Clocks) {
    let sysc = pac::SYSC;

    // 1. Unlock the clock and power registers.
    sysc.prcr_s().write_value(sysc_regs::PrcrS(PRCR_UNLOCK));

    // 2. Fall back to MOCO, so PLL1 and MOSC can be stopped and reprogrammed whatever the last
    //    program left running.
    sysc.mococr().write_value(sysc_regs::Mococr(0));
    if sysc.sckscr().read().0 != CKSEL_MOCO {
        sysc.sckscr().write_value(sysc_regs::Sckscr(CKSEL_MOCO));
        while sysc.sckscr().read().0 != CKSEL_MOCO {}
    }
    if sysc.pllcr().read().0 & 1 == 0 {
        sysc.pllcr().write_value(sysc_regs::Pllcr(1));
        while sysc.oscsf().read().0 & OSCSF_PLLSF != 0 {}
    }

    // 3. Main oscillator.
    if let Some(mosc) = config.mosc {
        if sysc.mosccr().read().0 & 1 == 0 {
            // Running already: MOMCR and MOSCWTCR may only change while it is stopped.
            sysc.mosccr().write_value(sysc_regs::Mosccr(1));
            while sysc.oscsf().read().0 & OSCSF_MOSCSF != 0 {}
        }
        sysc.momcr().write_value(sysc_regs::Momcr(momcr(mosc.0)));
        sysc.moscwtcr().write_value(sysc_regs::Moscwtcr(MOSCWTCR));
        sysc.mosccr().write_value(sysc_regs::Mosccr(0));
        while sysc.oscsf().read().0 & OSCSF_MOSCSF == 0 {}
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
    let mut cp = unsafe { cortex_m::Peripherals::steal() };
    cp.SCB.disable_dcache(&mut cp.CPUID);
    cp.SCB.disable_icache();
    // Safety: MCUVER is a read-only byte in the device information area.
    let version_a = unsafe { MCUVER.read_volatile() } == 1;
    let mscr_saved = if version_a {
        // Safety: MSCR is a CM85 system register; only the two ACTIVE bits are changed.
        unsafe {
            let v = MSCR.read_volatile();
            MSCR.write_volatile(v & !(MSCR_ICACTIVE | MSCR_DCACTIVE));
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
        sysc.vscr().write_value(sysc_regs::Vscr(vscm));
        while sysc.vscr().read().0 & VSCR_VSCMTSF != 0 {}
    }

    // 6. PLL1, from the main oscillator (PLSRCSEL = 0).
    if let Some(pll) = config.pll1 {
        let pllccr = ((pll.mul as u32 - 1) << 8) | ((pll.frac.bits() as u32) << 6) | pll.div.bits() as u32;
        sysc.pllccr().write_value(sysc_regs::Pllccr(pllccr));
        let pllccr2 = pll.p.bits() as u16 | (pll.q.bits() as u16) << 4 | (pll.r.bits() as u16) << 8;
        sysc.pllccr2().write_value(sysc_regs::Pllccr2(pllccr2));
        sysc.pllcr().write_value(sysc_regs::Pllcr(0));
        while sysc.oscsf().read().0 & OSCSF_PLLSF == 0 {}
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
    while sysc.sckscr().read().0 != config.sys.bits() {}
    cortex_m::asm::delay(30 * mhz_ceil(clocks.cpu0.0));

    // 9. Lock, then turn the caches on.
    sysc.prcr_s().write_value(sysc_regs::PrcrS(PRCR_LOCK));
    if let Some(v) = mscr_saved {
        // Safety: restores the MSCR value read above.
        unsafe {
            MSCR.write_volatile(v | MSCR_ICACTIVE | MSCR_DCACTIVE);
            cortex_m::asm::dsb();
            cortex_m::asm::isb();
        }
    }
    cp.SCB.enable_icache();
    cp.SCB.enable_dcache(&mut cp.CPUID);
}

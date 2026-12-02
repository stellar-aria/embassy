#![no_std]
#![no_main]

//! Rose only (the EK-RA8M2 has no SDRAM; `run-all` skips it): two IS42S16320F-7 on a 32-bit bus,
//! 128 MiB at 0x6800_0000, SDCLK 120 MHz from BCLKA, on Rose's pins (ra8m2_som
//! pinmap/allocation.py), I- and D-cache on throughout. Checks the memory itself:
//! - address-in-address over all 128 MiB, then its complement (each written whole, then read);
//! - walking ones on DQ0–DQ31;
//! - byte and halfword writes leave their neighbours alone (DQM0–3);
//! - the contents survive 1 s of self-refresh, written through the D-cache just before it;
//! - a DMA copy SRAM → SDRAM → SRAM is coherent, and the CPU reads what DMA wrote to SDRAM;
//! - word-copy throughput, logged.

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_ra::dma::{self, Dma};
use embassy_ra::rcc;
use embassy_ra::sdram::{BusWidth, Config, Grade, Pins32, Sdram};
use embassy_ra::time::Hertz;
use embassy_time::{Instant, Timer};
use panic_probe as _;

embassy_ra::bind_interrupts!(struct Irqs {
    IEL8 => dma::InterruptHandler;
});

#[repr(C, align(32))]
struct Block([u32; 1024]);
static mut SRAM_A: Block = Block([0; 1024]);
static mut SRAM_B: Block = Block([0; 1024]);

/// Address-in-address, optionally inverted.
fn pattern(i: usize, invert: bool) -> u32 {
    let v = (i as u32).wrapping_mul(0x9E37_79B9) ^ i as u32;
    if invert { !v } else { v }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_ra::init_primary(embassy_ra::Config::with_rcc(rcc::Config::pll_1ghz_sdram(Hertz::mhz(
        24,
    ))));
    let pins = Pins32 {
        a2: p.PA03,
        a3: p.PA02,
        a4: p.PA01,
        a5: p.PA00,
        a6: p.P503,
        a7: p.P504,
        a8: p.P505,
        a9: p.P506,
        a10: p.P507,
        a11: p.P508,
        a12: p.P509,
        a13: p.P510,
        a14: p.P608,
        a15: p.PD00,
        a16: p.PC15,
        dq0: p.P302,
        dq1: p.P301,
        dq2: p.P300,
        dq3: p.P112,
        dq4: p.P113,
        dq5: p.P114,
        dq6: p.P115,
        dq7: p.P609,
        dq8: p.PA11,
        dq9: p.PA12,
        dq10: p.PA13,
        dq11: p.PA14,
        dq12: p.P610,
        dq13: p.P611,
        dq14: p.P612,
        dq15: p.P613,
        dq16: p.PC14,
        dq17: p.PC13,
        dq18: p.PC12,
        dq19: p.PC11,
        dq20: p.PC10,
        dq21: p.PC09,
        dq22: p.PC08,
        dq23: p.PC07,
        dq24: p.PC06,
        dq25: p.PC05,
        dq26: p.PC04,
        dq27: p.PC03,
        dq28: p.PC02,
        dq29: p.PC01,
        dq30: p.PC00,
        dq31: p.P607,
        dqm0: p.P614,
        dqm1: p.PA05,
        dqm2: p.P615,
        dqm3: p.PA04,
        sdclk: p.PA15,
        cke: p.PA06,
        sdcs: p.P813,
        ras: p.PA10,
        cas: p.PA09,
        we: p.PA08,
    };
    let mut cp = unsafe { cortex_m::Peripherals::steal() };
    cp.SCB.enable_icache();
    cp.SCB.enable_dcache(&mut cp.CPUID);
    let mut sdram = defmt::unwrap!(Sdram::new_32bit(
        p.SDRAM,
        pins,
        Config::is42s16320f(Grade::G7, BusWidth::B32)
    ));
    defmt::assert_eq!(sdram.size(), 128 << 20);

    for invert in [false, true] {
        let m = sdram.memory();
        for (i, w) in m.iter_mut().enumerate() {
            *w = pattern(i, invert);
        }
        for (i, w) in m.iter().enumerate() {
            defmt::assert_eq!(*w, pattern(i, invert), "word {=usize} (inverted {=bool})", i, invert);
        }
    }
    defmt::info!("address patterns: all 128 MiB");

    {
        let m = sdram.memory();
        for bit in 0..32 {
            m[bit] = 1 << bit;
        }
        for bit in 0..32 {
            defmt::assert_eq!(m[bit], 1u32 << bit, "walking one, DQ{=usize}", bit);
        }
        // Bytes and halfwords: DQM masks the other lanes.
        m[64] = 0x1122_3344;
        let bytes = unsafe { core::slice::from_raw_parts_mut(m.as_mut_ptr().add(64) as *mut u8, 4) };
        bytes[1] = 0xAA;
        defmt::assert_eq!(m[64], 0x1122_AA44, "byte write (DQM)");
        let halves = unsafe { core::slice::from_raw_parts_mut(m.as_mut_ptr().add(64) as *mut u16, 2) };
        halves[1] = 0xBEEF;
        defmt::assert_eq!(m[64], 0xBEEF_AA44, "halfword write (DQM)");
    }
    defmt::info!("data lines and byte lanes");

    {
        let m = sdram.memory();
        for (i, w) in m.iter_mut().enumerate().step_by(4096) {
            *w = pattern(i, false);
        }
    }
    {
        let _sleep = defmt::unwrap!(sdram.enter_self_refresh());
        Timer::after_secs(1).await;
    }
    for (i, w) in sdram.memory().iter().enumerate().step_by(4096) {
        defmt::assert_eq!(*w, pattern(i, false), "after self-refresh, word {=usize}", i);
    }
    defmt::info!("self-refresh: contents kept over 1 s");

    let mut dma = Dma::new(p.DMAC00, Irqs);
    let (a, b) = unsafe {
        (
            &mut (*core::ptr::addr_of_mut!(SRAM_A)).0,
            &mut (*core::ptr::addr_of_mut!(SRAM_B)).0,
        )
    };
    for (i, w) in a.iter_mut().enumerate() {
        *w = pattern(i, true);
    }
    b.fill(0);
    let m = sdram.memory();
    dma.memcpy(&a[..], &mut m[1 << 20..(1 << 20) + 1024]).await;
    dma.memcpy(&m[1 << 20..(1 << 20) + 1024], &mut b[..]).await;
    defmt::assert!(a[..] == b[..], "DMA through SDRAM with the D-cache on");
    defmt::assert!(m[1 << 20..(1 << 20) + 1024] == a[..], "CPU read of DMA-written SDRAM");
    defmt::info!("DMA SRAM -> SDRAM -> SRAM coherent");

    let n = 4 << 20; // words: 16 MiB
    let t0 = Instant::now();
    let (lo, hi) = m.split_at_mut(n);
    hi[..n].copy_from_slice(&lo[..n]);
    let us = t0.elapsed().as_micros().max(1);
    defmt::info!("word copy 16 MiB: {=u64} MB/s", (16 << 20) as u64 / us);
    embassy_ra_tests::pass()
}

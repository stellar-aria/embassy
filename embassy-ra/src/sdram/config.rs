//! SDRAM geometry and datasheet timings to SDRAM controller register values (User's Manual
//! 15.3.11–15.3.21, 15.6.12), as pure functions so host tests pin every value.

use crate::pac::bus::regs::{Sdadr, Sdccr, Sdir, Sdmod, Sdrfcr, Sdtr};
use crate::time::Hertz;

/// The SDRAM data bus width (SDCCR.BSIZE, 15.3.11; the 8-bit bus space isn't offered).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BusWidth {
    B16,
    B32,
}

impl BusWidth {
    const fn bytes(self) -> usize {
        match self {
            Self::B16 => 2,
            Self::B32 => 4,
        }
    }
}

/// The SDRAM's organization, as the controller sees it (one chip, or two side by side on a 32-bit
/// bus).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Geometry {
    /// Row address bits, 11–13 (SDRAM A0–A12).
    pub row_bits: u8,
    /// Column address bits, 8–11 (SDADR.MXC, Table 15.36).
    pub col_bits: u8,
    /// Banks, 2 or 4 (BA0, BA1).
    pub banks: u8,
    pub bus: BusWidth,
}

impl Geometry {
    /// Bytes addressed.
    pub const fn size(&self) -> usize {
        (1usize << (self.row_bits + self.col_bits)) * self.banks as usize * self.bus.bytes()
    }
}

/// Datasheet timings, in picoseconds (the minimums), and the refresh requirement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Timing {
    /// The shortest clock period at CAS latency 2, if the part runs CL2.
    pub t_ck_cl2_ps: Option<u32>,
    /// The shortest clock period at CAS latency 3.
    pub t_ck_cl3_ps: u32,
    /// ACT to READ/WRITE (tRCD).
    pub t_rcd_ps: u32,
    /// PRE to ACT (tRP).
    pub t_rp_ps: u32,
    /// ACT to PRE (tRAS min).
    pub t_ras_ps: u32,
    /// ACT to ACT and REF to REF (tRC).
    pub t_rc_ps: u32,
    /// Write data to PRE (tDPL / tWR).
    pub t_wr_ps: u32,
    /// Self-refresh exit to the next command (tXSR).
    pub t_xsr_ps: u32,
    /// Refresh: `refresh_rows` auto-refreshes every `refresh_ms`.
    pub refresh_ms: u32,
    pub refresh_rows: u32,
}

/// The IS42S16320F speed grades (datasheet, AC characteristics).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Grade {
    /// -6: 166 MHz at CL3, 100 MHz at CL2.
    G6,
    /// -7: 143 MHz at CL3, 133 MHz at CL2.
    G7,
}

/// An SDRAM: its geometry and timings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    pub geometry: Geometry,
    pub timing: Timing,
}

impl Config {
    /// ISSI IS42S16320F (32M × 16: 13 row bits, 10 column bits, 4 banks, 8192 refreshes per 64 ms):
    /// one chip on a 16-bit bus, or two side by side on a 32-bit bus (Rose: 128 MiB). Timings from
    /// the datasheet's AC characteristics, commercial / industrial / A1 temperature.
    pub const fn is42s16320f(grade: Grade, bus: BusWidth) -> Self {
        let timing = match grade {
            Grade::G6 => Timing {
                t_ck_cl2_ps: Some(10_000),
                t_ck_cl3_ps: 6_000,
                t_rcd_ps: 18_000,
                t_rp_ps: 18_000,
                t_ras_ps: 42_000,
                t_rc_ps: 60_000,
                t_wr_ps: 12_000,
                t_xsr_ps: 70_000,
                refresh_ms: 64,
                refresh_rows: 8192,
            },
            Grade::G7 => Timing {
                t_ck_cl2_ps: Some(7_500),
                t_ck_cl3_ps: 7_000,
                t_rcd_ps: 15_000,
                t_rp_ps: 15_000,
                t_ras_ps: 37_000,
                t_rc_ps: 60_000,
                t_wr_ps: 14_000,
                t_xsr_ps: 67_000,
                refresh_ms: 64,
                refresh_rows: 8192,
            },
        };
        Self {
            geometry: Geometry {
                row_bits: 13,
                col_bits: 10,
                banks: 4,
                bus,
            },
            timing,
        }
    }
}

/// Why a configuration can't run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ConfigError {
    /// At this SDCLK a timing needs more cycles than its field holds (the field named), or the
    /// clock is above the part's fastest at CL3 ("sdclk").
    TooFast(&'static str),
    /// Rows, columns, banks or size outside what the controller addresses (128 MiB at 0x6800_0000).
    Geometry,
}

/// The controller's register values for a configuration at one SDCLK.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) struct Registers {
    pub sdccr: Sdccr,
    pub sdtr: Sdtr,
    pub sdrfcr: Sdrfcr,
    pub sdir: Sdir,
    pub sdadr: Sdadr,
    pub sdmod: Sdmod,
    /// CAS latency chosen.
    pub cl: u8,
}

impl core::fmt::Debug for Registers {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        // The register words, for test failures.
        write!(
            f,
            "Registers {{ sdccr: {:#x}, sdtr: {:#x}, sdrfcr: {:#x}, sdir: {:#x}, sdadr: {:#x}, sdmod: {:#x}, cl: {} }}",
            self.sdccr.0,  // raw-reg: a diagnostic dump of the register
            self.sdtr.0,   // raw-reg: a diagnostic dump of the register
            self.sdrfcr.0, // raw-reg: a diagnostic dump of the register
            self.sdir.0,   // raw-reg: a diagnostic dump of the register
            self.sdadr.0,  // raw-reg: a diagnostic dump of the register
            self.sdmod.0,  // raw-reg: a diagnostic dump of the register
            self.cl
        )
    }
}

/// The SDRAM area: 128 MiB at 0x6800_0000 (memory map, ch11).
pub(crate) const AREA_SIZE: usize = 128 << 20;
/// Initialization auto-refreshes: the datasheet asks for at least two; eight for margin.
const INIT_REFRESHES: u8 = 8;

/// SDCLK cycles covering at least `ps` picoseconds at `f`.
fn cycles(ps: u32, f: Hertz) -> u64 {
    (ps as u64 * f.0 as u64).div_ceil(1_000_000_000_000)
}

/// `cycles` as a field value `cycles − offset` no larger than `max`, else `TooFast(field)`.
fn field(cycles: u64, offset: u64, max: u64, name: &'static str) -> Result<u8, ConfigError> {
    let v = cycles.max(offset) - offset;
    if v > max {
        Err(ConfigError::TooFast(name))
    } else {
        Ok(v as u8)
    }
}

/// The register values for `c` at SDCLK `f` (15.3.11–15.3.21). Every timing is rounded up in
/// cycles, the refresh interval down; a value that doesn't fit is an error, never truncated.
pub(crate) fn registers(c: &Config, f: Hertz) -> Result<Registers, ConfigError> {
    let g = &c.geometry;
    if !(11..=13).contains(&g.row_bits)
        || !(8..=11).contains(&g.col_bits)
        || !matches!(g.banks, 2 | 4)
        || g.size() > AREA_SIZE
    {
        return Err(ConfigError::Geometry);
    }
    let t = &c.timing;
    // The clock period is at least tCK(CL) when f × tCK ≤ 1 s.
    let fits = |tck_ps: u32| f.0 as u64 * tck_ps as u64 <= 1_000_000_000_000;
    let cl: u8 = match t.t_ck_cl2_ps {
        Some(tck) if fits(tck) => 2,
        _ if fits(t.t_ck_cl3_ps) => 3,
        _ => return Err(ConfigError::TooFast("sdclk")),
    };
    // SDTR (15.3.20): RP, RCD, RAI are n + 1 cycles; WR 1 or 2. RAI also covers tRC − RP, and
    // must be at most RCD + CL, so RCD is raised to RAI − CL if need be.
    let rp = cycles(t.t_rp_ps, f).max(1);
    let rai = cycles(t.t_ras_ps, f)
        .max(cycles(t.t_rc_ps, f).saturating_sub(rp))
        .max(1);
    let rcd = cycles(t.t_rcd_ps, f).max(rai.saturating_sub(cl as u64)).max(1);
    let wr = cycles(t.t_wr_ps, f).max(1);
    let mut sdtr = Sdtr(0);
    sdtr.set_cl(cl);
    sdtr.set_wr(field(wr, 1, 1, "WR")? == 1);
    sdtr.set_rp(field(rp, 1, 7, "RP")?);
    sdtr.set_rcd(field(rcd, 1, 3, "RCD")?);
    sdtr.set_rai(field(rai, 1, 7, "RAI")?);
    // SDRFCR (15.3.15): RFC = interval / tCK − 1, rounded down; REFW + 1 cycles cover tRC and tXSR.
    let interval_ps = t.refresh_ms as u64 * 1_000_000_000 / t.refresh_rows.max(1) as u64;
    let rfc = (interval_ps * f.0 as u64 / 1_000_000_000_000).saturating_sub(1);
    if !(1..=0xFFF).contains(&rfc) {
        return Err(ConfigError::TooFast("RFC"));
    }
    let mut sdrfcr = Sdrfcr(0);
    sdrfcr.set_rfc(rfc as u16);
    sdrfcr.set_refw(field(cycles(t.t_rc_ps, f).max(cycles(t.t_xsr_ps, f)), 1, 15, "REFW")?);
    // SDIR (15.3.18): ARFI n + 3 cycles between the init refreshes (tRC), ARFC of them, PRC n + 3
    // cycles after the precharge (tRP).
    let mut sdir = Sdir(0);
    sdir.set_arfi(field(cycles(t.t_rc_ps, f), 3, 15, "ARFI")?);
    sdir.set_arfc(INIT_REFRESHES);
    sdir.set_prc(field(rp, 3, 7, "PRC")?);
    // SDADR.MXC (Table 15.36): the row shifts by the column bits.
    let mut sdadr = Sdadr(0);
    sdadr.set_mxc(g.col_bits - 8);
    // SDMOD (15.3.21): the JEDEC mode register: burst length 1 (note 1), sequential, CL (note 2).
    let mut sdmod = Sdmod(0);
    sdmod.set_mr((cl as u16) << 4);
    // SDCCR (15.3.11): the bus width; EXENB is the driver's to set.
    let mut sdccr = Sdccr(0);
    sdccr.set_bsize(match g.bus {
        BusWidth::B16 => 0b00,
        BusWidth::B32 => 0b01,
    });
    Ok(Registers {
        sdccr,
        sdtr,
        sdrfcr,
        sdir,
        sdadr,
        sdmod,
        cl,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const F133: Hertz = Hertz(133_333_333);
    const F125: Hertz = Hertz(125_000_000);

    // IS42S16320F -6 at 133.33 MHz (tCK 7.5 ns): tCK2 10 ns > 7.5, so CL3 (tCK3 6 ns). RP ⌈18 / 7.5⌉
    // = 3 (field 2); RAI max(⌈42 / 7.5⌉ = 6, ⌈60 / 7.5⌉ − RP = 5) = 6 (field 5, ≤ RCD + CL);
    // RCD max(⌈18 / 7.5⌉ = 3, RAI − CL = 3) = 3 (field 2); WR ⌈12 / 7.5⌉ = 2 (bit 1). RFC ⌊7812.5 /
    // 7.5⌋ − 1 = 1040; REFW + 1 = max(tRC 8, ⌈tXSR 70 / 7.5⌉ = 10) = 10 (field 9). ARFI + 3 = tRC 8
    // (field 5), ARFC 8, PRC + 3 ≥ tRP 3 (field 0). MXC 10 columns = 10. SDMOD CL3 << 4, BL 1.
    // SDCCR 32-bit (BSIZE 01).
    #[test]
    fn is42s16320f_at_133mhz() {
        let r = registers(&Config::is42s16320f(Grade::G6, BusWidth::B32), F133).unwrap();
        assert_eq!(r.sdtr.0, 3 | 1 << 8 | 2 << 9 | 2 << 12 | 5 << 16);
        assert_eq!(r.sdrfcr.0, 1040 | 9 << 12);
        assert_eq!(r.sdir.0, 5 | 8 << 4);
        assert_eq!(r.sdadr.0, 0b10);
        assert_eq!(r.sdmod.0, 3 << 4);
        assert_eq!(r.sdccr.0, 0b01 << 4);
        // 16-bit: BSIZE 00, the rest the same.
        let r16 = registers(&Config::is42s16320f(Grade::G6, BusWidth::B16), F133).unwrap();
        assert_eq!(r16.sdccr.0, 0);
        assert_eq!(r16.sdtr.0, r.sdtr.0);
    }

    // -6 at 125 MHz (tCK 8 ns): CL3; RP ⌈18 / 8⌉ = 3; RAI max(⌈42 / 8⌉ = 6, ⌈60 / 8⌉ − 3 = 5) = 6;
    // RCD 3; WR ⌈12 / 8⌉ = 2. RFC ⌊7812.5 / 8⌋ − 1 = 975; REFW + 1 = max(8, ⌈70 / 8⌉ = 9) = 9.
    #[test]
    fn is42s16320f_at_125mhz() {
        let r = registers(&Config::is42s16320f(Grade::G6, BusWidth::B32), F125).unwrap();
        assert_eq!(r.sdtr.0, 3 | 1 << 8 | 2 << 9 | 2 << 12 | 5 << 16);
        assert_eq!(r.sdrfcr.0, 975 | 8 << 12);
        assert_eq!(r.sdir.0, 5 | 8 << 4);
    }

    // -7 at 133.33 MHz: tCK2 7.5 ns, so CL2. RP ⌈15 / 7.5⌉ = 2 (field 1); RAI max(⌈37 / 7.5⌉ = 5,
    // 8 − 2 = 6) = 6 (field 5); RCD max(⌈15 / 7.5⌉ = 2, RAI − CL = 4) = 4 (field 3); WR ⌈14 / 7.5⌉ =
    // 2. REFW + 1 = max(8, ⌈67 / 7.5⌉ = 9) = 9 (field 8). SDMOD CL2.
    #[test]
    fn is42s16320f_g7_at_133mhz() {
        let r = registers(&Config::is42s16320f(Grade::G7, BusWidth::B32), F133).unwrap();
        assert_eq!(r.sdtr.0, 2 | 1 << 8 | 1 << 9 | 3 << 12 | 5 << 16);
        assert_eq!(r.sdrfcr.0, 1040 | 8 << 12);
        assert_eq!(r.sdmod.0, 2 << 4);
    }

    #[test]
    fn sdram_timing_limits() {
        // -7 can't run at 166 MHz (tCK3 7 ns > 6.02 ns).
        assert_eq!(
            registers(&Config::is42s16320f(Grade::G7, BusWidth::B32), Hertz(166_000_000)),
            Err(ConfigError::TooFast("sdclk"))
        );
        // A part needing more than 4 cycles of RCD at this clock.
        let mut c = Config::is42s16320f(Grade::G6, BusWidth::B32);
        c.timing.t_rcd_ps = 40_000;
        assert_eq!(registers(&c, F133), Err(ConfigError::TooFast("RCD")));
        // Geometry the controller can't address.
        let mut c = Config::is42s16320f(Grade::G6, BusWidth::B32);
        c.geometry.col_bits = 12;
        assert_eq!(registers(&c, F133), Err(ConfigError::Geometry));
        let mut c = Config::is42s16320f(Grade::G6, BusWidth::B32);
        c.geometry.row_bits = 14;
        assert_eq!(registers(&c, F133), Err(ConfigError::Geometry));
    }

    #[test]
    fn refresh_rounds_down() {
        let c = Config::is42s16320f(Grade::G6, BusWidth::B32);
        // The interval between auto-refreshes is (RFC + 1) SDCLK cycles: never longer than
        // 64 ms / 8192 = 7812.5 ns, and one more cycle would be.
        for f in [F133, F125, Hertz(100_000_000)] {
            let rfc = registers(&c, f).unwrap().sdrfcr.rfc() as u64;
            let ps = |cycles: u64| cycles * 1_000_000_000_000 / f.0 as u64;
            assert!(ps(rfc + 1) <= 7_812_500, "{f:?}");
            assert!(ps(rfc + 2) > 7_812_500, "{f:?}");
        }
    }

    #[test]
    fn sizes() {
        // 2^13 rows × 2^10 columns × 4 banks × 4 bytes = 128 MiB on 32 bits; 64 MiB on 16.
        assert_eq!(Config::is42s16320f(Grade::G6, BusWidth::B32).geometry.size(), 128 << 20);
        assert_eq!(Config::is42s16320f(Grade::G6, BusWidth::B16).geometry.size(), 64 << 20);
    }
}

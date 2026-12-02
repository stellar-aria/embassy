# embassy-ra milestone 5: OSPI (XIP and program/erase) — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** An Embassy driver for the RA8M2's OSPI unit 0 that drives an octal NOR flash in 1S-1S-1S and 8D-8D-8D:
manual commands, memory-mapped reads that code can execute from (XIP), and program/erase through
`embedded-storage` (blocking) and `embedded-storage-async`. It is proven on the EK-RA8M2's Macronix MX25LW51245G.

**Architecture:**
- **`ospi::Ospi<'d>`** (new `embassy-ra/src/ospi.rs`): the controller.
  - Pins: SCLK, the chip select (CS0 or CS1), SIO0–7, DQS, and an optional OM_RESET.
  - Clock: OCTACLK, from PLL1Q through a new `rcc` call.
  - Manual commands: direct mode (44.3.2.1), up to 8 data bytes. Status polls: periodic mode (44.3.2.2).
  - Memory map: reads through the map (prefetch on). Program through the map with write combination
    (44.3.3.2–3, 64-byte frames), as the manual's own flash flow (Fig 44.31) does.
  - Automatic DS calibration (44.3.1.4) for 8D.
  - It knows no flash commands.
- **`ospi::flash`** (new `embassy-ra/src/ospi/flash.rs`): `OspiFlash<'d, D: FlashDevice>`.
  - Device knowledge sits in a `FlashDevice` profile: opcodes per protocol, latencies, the mode switch, status bits,
    sizes and timeouts.
  - Two profiles: `Mx25lw51245g` (tested on the EK) and `S28hl512t` (Rose's part, written from its datasheet and
    reviewed only until Rose hardware exists).
  - Implements `ReadNorFlash`/`NorFlash` and their async versions. It keeps the memory map, prefetch buffer and
    D/I-caches coherent after every program and erase.
- **Proof on the EK-RA8M2** (Kate, 2026-12-01: tests may erase and program **only the top 1 MB**, flash offsets
  0x03F0_0000–0x03FF_FFFF):
  - ID and SFDP;
  - erase/program/read round trips in both protocols;
  - code executed from flash and then reprogrammed;
  - 8D read throughput against 1S;
  - async erase running beside another task;
  - recovery from a device left in 8D.

**Tech Stack:** as milestone 4, plus `embedded-storage` 0.3 and `embedded-storage-async` 0.4 (the versions embassy-rp
and embassy-stm32 use).

**Spec:** `docs/superpowers/specs/2026-12-01-embassy-ra-design.md`, specifically:
- v1 scope "Memory: … OSPI (memory-mapped reads and XIP, program/erase)";
- "External: … OSPI0 at 0x8000_0000";
- Milestone order item 5;
- "Driver APIs: follow Embassy conventions … async and blocking variants".

Kate's choices (2026-12-01): a generic driver with both profiles; tests confined to the top 1 MB; SPI plus octal DDR.

Builds on branch `ra/m4-ssie`; the work is on branch `ra/m5-ospi`.

## Global Constraints

- Everything from milestones 1–4 holds:
  - MIT OR Apache-2.0; never open `ra-hal` / `ra-metapac`; Secure only;
  - commit messages short and lowercase, no co-author lines; never push;
  - cite manual and datasheet sections;
  - no allocation, locks or blocking in interrupt handlers;
  - run each task's tests, the full suite at the end;
  - one final review whose findings are all fixed, Minors included.
- `ra-data` work happens on its `main`, as for SSIE.
- **Never write a one-time-programmable or non-volatile device setting.** On the MX25LW51245G:
  - NV-CR2 (CR2 addresses ≥ 0x4000_0000) and its FTRLKDN lock bit (0x4000_0100) are OTP (datasheet 9-3 notes 1–2);
  - WPSEL (0x68) is OTP (10-27);
  - the configuration register's TB bit is OTP (9-2).

  On the S28HL512T, every `…N` register (WRARG to addresses below 0x0080_0000) is non-volatile, and changing them
  changes how the part boots. The driver writes only volatile registers: MX CR2 0x0000_0000 and 0x0000_0300; S28 CFR5V
  0x0080_0006, CFR3V 0x0080_0004 and CFR2V 0x0080_0003.
- **Test region:** hardware tests erase and program only flash offsets 0x03F0_0000–0x03FF_FFFF. Every test routes
  addresses through one helper, `embassy_ra_tests::ospi_region(offset) -> u32`, which panics outside it.
- **Manual:** `~/Skyline/ra8m2_som/docs/reference/mcu/ra8m2-group-users-manual-hardware/`:
  - ch50 OSPI (section 44): registers 44.2, protocol modes Table 44.3, manual commands 44.3.2, memory map 44.3.3,
    patterns 44.3.4, calibration 44.3.1.4, flows 44.3.7, usage notes 44.5;
  - ch15 clocks: OCTACKCR 9.2.45, OCTACKDIVCR 9.2.40 and the switching procedure under 9.2.45;
  - ch17 MSTPCRB.MSTPB16 (OSPI0 + DOTF0; write only with OCTACLK stable);
  - ch11 Fig 5.4: OSPI0 CS0 at 0x8000_0000, CS1 at 0x9000_0000, 256 MB each;
  - ch20 ICU events OSPI0_ERR 0x0BB, OSPI0_CMP 0x0BC;
  - ch68 Table 62.64: SCLK ≤ 60 MHz SDR without DQS, ≤ 166 MHz DDR at VSCR_1.
- **Controller facts (OSPI0_B at 0x4026_8000; SVD peripheral `OSPI0_B`).** The implementer reads exact bit positions
  from the manual and the generated pac.
  - SCLK = OCTACLK / 2.
  - Registers:
    - LIOCFGCSn.PRTMD: 0x000 for 1S-1S-1S, 0x3FF for 8D-8D-8D.
    - CMCFG0CSn.FFMT: 00 for normal, 01 for 8D profile 1.0, which takes a 2-byte command.
    - CDTBUFn: CMDSIZE must be 2 in 8D; DATASIZE 0–8 (> 0 for reads); TRTYPE 0 = read.
    - CDCTL0: TRREQ, PERMD, CSSEL, TRNUM.
    - CDCTL2.PERMSK: 1 = ignore that bit.
    - INTS/INTC/INTE: CMDCMP 0, PATCMP 1, PERTO 3, DSTOCS0/1 4/5, BUSERRCH0 20, CAFAILCS0/1 28/29, CASUCCS0/1 30/31.
    - BMCTL0: CH0CSnACC (00 none, 01 R, 11 R/W); change it only after the communication-stop flow (44.3.7.2).
    - BMCFGCH0: PREEN, MWRCOMB, MWRSIZE (0x0F = 64 B); with combination on, only 64-bit writes.
    - BMCTL1: PBUFCLRCH0 (only with COMSTT.MEMACCCH0 = 0), MWRPUSHCH0.
    - LIOCTL: RSTCS0 drives OM_RESET. Bits 0 and 17 must be written 1.
    - CCCTL0–7CSn: calibration, CANOWR to skip its write.
    - WRAPCFG.DSSFTCSn: the DS delay.
    - LIOCFGCSn.DDRSMPEX: the DDR sampling window, chosen with the tCKHDSH formula in Table 62.64.
- **EK-RA8M2 wiring** (EK user's manual 6.5, pin table `R7KA8M2JF-pinfunctions.yaml`, all at PSEL 28):
  - P808 OM_0_SCLK;
  - **P104 OM_0_CS1** (so the flash is on CS1, mapped at **0x9000_0000**);
  - P100/P803/P103/P101/P102/P800/P802/P804 OM_0_SIO0–7;
  - P801 OM_0_DQS; P106 OM_0_RESET; P105 OM_0_ECSINT1 (not supported on OSPI0; leave it unrouted).

  CS0 is P107. Rose may use either chip select, so the driver supports both.
- **MX25LW51245G** (Macronix datasheet PM2549 Rev. 0.00, 2019-06-04, "Advanced Information", obtained from a
  distributor mirror. Re-check against a newer revision if one is found.)
  - ID: RDID 9F → C2 86 3A.
  - Geometry: 64 MB; 4 KB sectors, 64 KB blocks, 256 B pages, 16 MB banks (read-while-write); ECC per 16-byte chunk
    (Table 13).
  - Timing: SPI and octal up to 133 MHz; tPP 0.15/0.75 ms, tSE 25/400 ms, tBE 250/2000 ms (typ/max); OM_RESET low
    ≥ 10 µs, then 35 µs to ready, ≤ 12 ms if it interrupted an erase (5491–5509).
  - Status: SR WIP bit 0, WEL bit 1. BP3–0 are 0 at power-up (unprotected).
  - SPI opcodes (8-1): READ4B 13, FAST_READ4B 0C (8 dummy), PP4B 12, SE4B 21, BE4B DC, WREN 06, RDSR 05, RDID 9F,
    RDSFDP 5A (3-byte address, 8 dummy), RDCR2 71 / WRCR2 72 (4-byte address), RSTEN 66 / RST 99.
  - OPI opcodes (8-2): two bytes, opcode then its inverse.
    - Commands: 8DTRD EE11, PP4B 12ED, SE4B 21DE, BE4B DC23, WREN 06F9, RST 9966.
    - Commands with a 4-byte address of 0 and 4 dummy cycles: RDSR 05FA, RDID 9F60, RDCR2 718E.
    - WRCR2 728D. RSTEN 6699.
    - The DTR start address must be even. Read dummy cycles are 20 at CR2 0x300 DC = 000 (the default, valid to
      133 MHz).
  - Entering DTR OPI: WREN, then WRCR2 at 0x0000_0000 with value 0x02 (volatile). Hardware reset or RST returns it
    to SPI.
  - Byte order: DOPI data goes D1 D0 D3 D2 on the wire (10-14; EK manual 6.5.1). Data written in one mode must be
    read in the same mode.
- **S28HL512T** (Infineon datasheet in `~/Skyline/ra8m2_som/docs/reference/memory/S28HS512T_S28HL512T_S28Hx01GT/`)
  - ID: RDIDN 9F → 34 5A 1A.
  - Geometry: 64 MB. The factory default is hybrid: 32 × 4 KB at the bottom, one 128 KB sector, then 255 × 256 KB
    (Table 9). The program buffer is 256 B.
  - ECC: with ECC12S = 1 by default, programming a 16-byte unit twice without an erase is a program error.
  - Status: STR1 RDYBSY bit 0, WRPGEN bit 1, ERSERR bit 5, PRGERR bit 6. With an error bit set, RDYBSY stays 1 until
    CLPEF 82.
  - SPI opcodes (Table 81): RDSR1 05, WRENB 06, fast read 0B (address length per ADRBYT; 8 latency), PRPGE_4 12,
    ER004_4 21, ER256_4 DC, RSFDP 5A, RDARG 65, WRARG 71, CLPEF 82, 66/99 reset.
  - Octal DDR (Table 82): the opcode is sent twice (not inverted).
    - Commands: read EEEE (20 latency, MEMLAT default, 166 MHz), 1212, 2121, DCDC, 0606, 6565, 7171.
    - Commands with 4 dummy address bytes: RDSR1 0505, RDIDN 9F9F.
    - Register reads need CFR3V VRGLAT = 10 (5 cycles) above 25 MHz.
  - Entering 8D: WREN, then WRARG CFR5V 0x0080_0006 = 0x43.
  - Timing: max SPI and DDR clock 166 MHz; tSE 4 KB 335 ms max, 256 KB 2677 ms max; tPP 2.175 ms max; RESET# low
    ≥ 200 ns, then 450 µs.
  - DDR byte order: no swap, per SFDP.
- **Clocks:** under `pll_1ghz`, PLL1Q = 2 GHz / 6 = 333.33 MHz.
  - OCTACLK divisors are 1, 2, 3, 4, 5, 6, 8, 10, 16 and 32.
  - Hence SCLK is 55.6 MHz in 1S (OCTACLK = PLL1Q / 3, under the 60 MHz SDR limit) and 83.3 MHz in 8D
    (PLL1Q / 2, under both parts' 133/166 MHz).

## Review Focus

1. **A profile that writes non-volatile or OTP state** (MX NV-CR2, WPSEL or TB; S28 `…N` registers) would change a
   board forever. Each profile's command sequences must use only volatile targets, enforced by a host test over
   every sequence the profile can emit (Task 3).
2. **A device left in 8D by an earlier program, a debugger reset or a panic:**
   - `OspiFlash::new` must bring it back to 1S: OM_RESET if the pin is given, otherwise the profile's in-band reset
     sent in 8D and then in 1S;
   - it must not report a wrong ID;
   - it must not program anything in the wrong protocol.

   Test `ospi_recover` (Task 4).
3. **Stale data after program or erase:**
   - Memory-mapped reads and code fetched from the map must see the new contents.
   - That means clearing the prefetch buffer (BMCTL1.PBUFCLRCH0), cleaning and invalidating the D-cache, and
     invalidating the I-cache for the range.

   Tests `ospi_flash` (Task 3) and `ospi_xip` (Task 5).
4. **Unaligned, page-crossing, double-written or out-of-range writes:**
   - Writes split at page boundaries (the program buffer wraps within its page).
   - Offsets and lengths not multiples of 16 → `NorFlashErrorKind::NotAligned`.
   - Past the end → `OutOfBounds`.
   - A 16-byte unit written twice without an erase is not supported: no `MultiwriteNorFlash`.

   Test `ospi_flash` (Task 3).
5. **A program or erase that fails or never finishes:**
   - S28 error bits keep the part busy until CLPEF.
   - Every busy poll is bounded by the profile's maximum time plus margin, and reports `Error::Timeout` or
     `Error::Device` rather than hanging.
   - A dropped async erase future must leave the next operation waiting for the part, not issuing commands into a
     busy part.

   Host tests of status decoding (Task 3); test `ospi_async` (Task 6).

---

### Task 1: OSPI block, pins, OCTACLK

**Files:**
- Modify (ra-data): `ra-data-gen/src/extract.rs` (BLOCKS gains `("OSPI0_B", "ospi_v1")`), `metapac-check` (an `ospi_block` check: OSPI0_B at 0x4026_8000, CDTBUF/CDABUF/CDD0BUF/CDD1BUF as 4-element arrays, CMCFG0/1/2 and LIOCFG per CS, CCCTL0–7 per CS); regenerate.
- Modify: `embassy-ra/build.rs` (`foreach_ospi_pin!` from PSEL 28 entries: `OM_0_SCLK`, `OM_0_CS0`, `OM_0_CS1`, `OM_0_SIO0`–`7`, `OM_0_DQS`, `OM_0_RESET`), `embassy-ra/src/rcc/plan.rs` (`Clocks` gains `pll1q: Option<Hertz>`, `pll1r: Option<Hertz>`), `embassy-ra/src/rcc/ra8m2.rs` / `mod.rs` (`rcc::set_octaclk`), `embassy-ra/src/lib.rs` (`pub mod ospi;`), `embassy-ra/Cargo.toml` (`embedded-storage = "0.3.1"`, `embedded-storage-async = "0.4.1"`).
- Create: `embassy-ra/src/ospi.rs` (pin traits, `OctaClock`, `sclk_plan`).
- Test: `tests/ra/src/bin/ospi_pins.rs`; host tests in `ospi.rs` and `rcc/plan.rs`.

**Interfaces:**
- Produces:
  - `pub trait SclkPin`, `CsPin { fn cs(&self) -> u8 }` (0 or 1), `SioPin { fn index(&self) -> u8 }`, `DqsPin`, `ResetPin`. Each also has `fn psel(&self) -> u8`.
  - `pub(crate) fn sclk_plan(pll1q: Hertz, max_sclk: Hertz) -> Option<(u8 /*OCTACKDIV code*/, Hertz /*SCLK*/)>`: the fastest SCLK = PLL1Q / div / 2 ≤ `max_sclk`.
  - `pub(crate) fn set_octaclk(src: OctaClkSrc, div_code: u8)`, following the switching procedure under 9.2.45 (MSTPB16/17 set first when leaving a 1/n setting, then OCTACKSREQ / OCTACKSRDY).
  - `Clocks::pll1q`.

- [ ] **Step 1: Write the failing tests.**
  - Host tests:
    - `sclk_plan(Hertz(333_333_333), Hertz::mhz(60))` → `(code for /3, 55_555_555)`.
    - `sclk_plan(Hertz(333_333_333), Hertz::mhz(133))` → `(code for /2, 83_333_333)`.
    - `sclk_plan(…, Hertz::mhz(166))` → `(/1, 166_666_666)`.
    - `sclk_plan(…, Hertz::mhz(1))` → `(/32 code 0b1001, 5_208_333)`.
    - The codes come from Table 9.2.40: /1 0000, /2 0001, /4 0010, /6 0011, /8 0100, /3 0101, /5 0110, /10 0111, /16 1000, /32 1001.
    - `pll_1ghz` gives `clocks.pll1q == Some(Hertz(333_333_333))`.
  - ra-data: `metapac-check ospi_block`.
  - Hardware test `ospi_pins`:
    - Build an `Ospi` on the EK pins (CS1, with reset).
    - Each pin reads PSEL 28 with PMR set.
    - SCLK, SIO and DQS are at high-speed high drive, CS at middle drive (Table 62.64 conditions).
    - OCTACKCR reads PLL1Q with OCTACKSRDY = 0. MSTPB16 = 0.
    - After drop: every PFS is back to its value from before, and MSTPB16 = 1.
- [ ] **Step 2: Run them; see them fail.**
  - Host tests: unresolved names.
  - `ospi_pins`: compile error, no `ospi`.
- [ ] **Step 3: Implement.**
  - Add the block, the pin generator, `Clocks::pll1q/pll1r` (computed where `plan.rs` already checks PLL1Q/R), `set_octaclk` and `sclk_plan`.
  - `Ospi::new` is a skeleton in this task: claim the peripheral, route the pins, set OCTACLK, clear MSTPB16 and read it back. `Drop` reverses this.
- [ ] **Step 4: Run.**
  - Host tests pass.
  - `metapac-check` passes.
  - `cargo run --release --bin ospi_pins` → `Test OK`.
  - Re-run `clocks`, `spi_rate` and `adc_diag` (anything reading `Clocks`) → `Test OK`.
- [ ] **Step 5: Commit** ra-data "ra-data: ospi block"; embassy "embassy-ra: ospi pins and octaclk".

### Task 2: manual commands in 1S-1S-1S

**Files:** Modify `embassy-ra/src/ospi.rs`. Test `tests/ra/src/bin/ospi_id.rs`; host tests.

**Interfaces:**
- Consumes: Task 1's pin traits and `sclk_plan`.
- Produces:
  - `pub enum Protocol { S1, D8 }`.
  - `pub struct Command { pub protocol: Protocol, pub cmd: u16, pub addr: Option<(u32, u8 /*bytes 1–4*/)>, pub latency: u8 }`.
    - In 1S the command is `cmd >> 8`.
    - In 8D it is the full 16 bits.
  - `pub fn command(&mut self, c: &Command) -> Result<(), Error>`.
  - `pub fn read(&mut self, c: &Command, data: &mut [u8]) -> Result<(), Error>` and `pub fn write(&mut self, c: &Command, data: &[u8]) -> Result<(), Error>`, for 1–8 bytes. More panics.
  - `pub fn reset_device(&mut self)`: OM_RESET low for `Config::reset_low` (default 10 µs), then high, then wait `Config::reset_recovery` (default 450 µs, which covers both parts' read-ready times). It panics if no reset pin was given.
  - `pub fn send_reset_pattern(&mut self)`: the JEDEC reset signalling of 44.3.4.2.
  - `pub enum Error { Timeout, DsTimeout, Calibration, Device(u8), Bus, WrongId([u8; 3]), NotAligned, OutOfBounds }`.
    - The last three come from `OspiFlash`.
    - `NorFlashError::kind` maps NotAligned and OutOfBounds to their kinds, and everything else to `Other`.
  - `pub(crate) fn cdtbuf(c: &Command, data_len: u8, read: bool) -> u32`: the encoding, host-tested.
  - `pub struct Config { pub max_sclk_s1: Hertz /*60 MHz*/, pub max_sclk_d8: Hertz /*133 MHz*/, pub cs_idle_cycles: u8 /*CSMIN+1, default 8*/, pub reset_low: Duration, pub reset_recovery: Duration }`, where `Duration` is a `u32` of µs.
  - `Ospi::new(peri: Peri<'d, OSPI0>, sclk, cs, sio: [Peri<'d, impl SioPin>; 8]` (or eight arguments), `dqs, reset: Option<Peri<'d, impl ResetPin>>, config) -> Self`.
- The manual-command flow (44.3.2.1):
  1. Wait for TRREQ = 0 and clear CMDCMP.
  2. Fill buffer 0.
  3. Set TRREQ with CSSEL from the pin's `cs()`.
  4. Poll CMDCMP with a bounded wait (1 ms); past it, return `Err(Timeout)`.
  5. Check DSTOCS and BUSERRCH0.
  6. Copy data out of CDD0/1BUF0, low byte first.

- [ ] **Step 1: Write the failing tests.**
  - Host tests:
    - `cdtbuf` for RDID 1S `{cmd: 0x9F00, addr: None, latency: 0}`, read of 3: CMDSIZE 1, ADDSIZE 0, DATASIZE 3, LATE 0, TRTYPE 0, CMD 0x9F00.
    - RDSFDP 1S `{0x5A00, Some((0, 3)), 8}` read of 8.
    - SE4B 8D MX `{0x21DE, Some((0x03F0_0000, 4)), 0}`, no data: CMDSIZE 2, TRTYPE 1.
    - RDSR 8D MX `{0x05FA, Some((0, 4)), 4}` read of 2.
    - Each assertion is the exact u32.
  - Hardware test `ospi_id`:
    - `reset_device()`.
    - RDID (1S) → `[0xC2, 0x86, 0x3A]`.
    - RDSR → WIP = 0, WEL = 0.
    - RDCR2 at address 0 → 0x00 (SPI mode).
    - RDSFDP at 0 → `b"SFDP"` in the first four bytes.
    - WREN then RDSR shows WEL = 1. WRDI then WEL = 0.
    - `send_reset_pattern()` then RDID still reads C2 86 3A.
    - A 9-byte read panics (checked in a separate `#[should_panic]` host test of the length check).
- [ ] **Step 2: Run; see them fail.** The names don't exist yet.
- [ ] **Step 3: Implement.**
  - The configuration flow (44.3.7.1): PRTMD 0, FFMT 00, CSMIN, SDR sampling. LIOCTL keeps bits 0 and 17 set.
  - The command path, the reset pin and the pattern.
- [ ] **Step 4: Run.**
  - Host tests pass.
  - `ospi_id` → `Test OK`.
  - Re-run `ospi_pins`.
- [ ] **Step 5: Commit** "embassy-ra: ospi manual commands".

### Task 3: flash profiles; memory map; 1S program and erase

**Files:** Create `embassy-ra/src/ospi/flash.rs` (`OspiFlash`, `FlashDevice`, `Mx25lw51245g`, `S28hl512t`). Modify `embassy-ra/src/ospi.rs` (map setup, map writes). Modify `tests/ra/src/lib.rs` (`ospi_region`). Test `tests/ra/src/bin/ospi_flash.rs`; host tests.

**Interfaces:**
- Consumes: Task 2's `Command`, `read`/`write`/`command`, `reset_device`.
- Produces:
  - `pub trait FlashDevice`:
    - Constants: `const ID: [u8; 3]`, `const SIZE: u32`, `const PAGE: u32`, `const ERASE_SIZE: u32` (MX 4096; S28 262144, where the bottom 256 KB is erased with 32 × 4 KB and one 128 KB, see Table 9), `const WRITE_SIZE: u32 = 16`.
    - Timeouts: `const T_PROGRAM_MAX_US`, `T_ERASE_MAX_US`.
    - `fn cmd(op: Op, p: Protocol) -> Command`, for `Op ∈ { ReadId, ReadStatus, WriteEnable, Read, Program, Erase, ClearErrors, ResetEnable, Reset }`.
    - `fn status(sr: u8) -> Status`, where `Status { busy, write_enabled, error: Option<u8> }`.
    - `fn enter_d8() -> &'static [Step]` and `fn d8_latency() -> u8`.
    - `Step` is `Command` plus 0–1 data bytes.
  - Map API on `Ospi`:
    - `pub(crate) fn map_read(&mut self, cmd: &Command)`;
    - `map_write(&mut self, cmd: &Command)`;
    - `map_stop(&mut self)` (44.3.7.6);
    - `clear_prefetch(&mut self)`;
    - `map_base(&self) -> u32` (0x8000_0000 + 0x1000_0000 × cs).
  - `pub struct OspiFlash<'d, D>`:
    - `new(ospi: Ospi<'d>, device: D) -> Result<Self, Error>`. It resets to 1S (see Task 4's recovery) and checks the ID; a mismatch is `Error::WrongId([u8; 3])`.
    - It implements `ErrorType`, `ReadNorFlash` (READ_SIZE 1) and `NorFlash` (WRITE_SIZE 16, ERASE_SIZE `D::ERASE_SIZE`).
    - `pub fn mapped(&self) -> &[u8]`: the device's bytes through the map, borrowed so nothing programs meanwhile.
- **Program** (Fig 44.31). For each ≤ 64-byte piece that doesn't cross a page:
  1. WREN (manual command).
  2. Map writes of `u64`s at `map_base + offset`. Combination is on, MWRSIZE is 64 B, and the source is copied through an aligned `u64` buffer.
  3. BMCTL1.MWRPUSHCH0.
  4. Poll status until not busy, bounded by `T_PROGRAM_MAX_US + 10 %`. An error bit is `Error::Device(sr)`, after ClearErrors.
- **Erase:** WREN, then the erase command with a 4-byte address and no data, then the same poll with `T_ERASE_MAX_US`.
- After any program or erase over `[a, b)`, clean and invalidate the prefetch buffer, the D-cache and the I-cache for the mapped range, in that order.

- [ ] **Step 1: Write the failing tests.**
  - Host tests:
    - `profiles_volatile_only`. For both profiles, for every `Op` × `Protocol` and every `enter_d8()` step:
      - no opcode 0x68 (WPSEL) or 0x01 (WRSR/WRCR, which can reach the OTP TB bit);
      - MX WRCR2 (0x72 / 0x728D) only to addresses 0x0000_0000 or 0x0000_0300;
      - S28 WRARG (0x71 / 0x7171) only to addresses ≥ 0x0080_0000.
    - `mx_status_decode`: 0x03 → busy and write-enabled; 0x00 → idle.
    - `s28_status_decode`: 0x61 → busy with `error == Some(0x61)` (the bit-6 program error).
    - `erase_spans`:
      - MX `[0x03F0_0000, 0x03F0_2000)` → two 4 KB erases;
      - S28 `[0, 0x40000)` → 32 × 4 KB at 0..0x20000, then 1 × at 0x20000.
    - `program_pieces`: a 512-byte write at offset 0x80 into 256 B pages → pieces (0x80, 64)…(0xC0, 64), then (0x100, 64)…, never crossing 0x100 or 0x200.
  - Hardware test `ospi_flash` (MX, 1S, all addresses via `ospi_region`):
    - Erase the 4 KB at 0x03F0_0000. Reading 4096 bytes gives all 0xFF, both via `ReadNorFlash::read` and via `mapped()`.
    - Program 256 bytes of `i as u8 ^ 0x5A` at 0x03F0_0000 and read them back both ways.
    - Program 512 bytes at 0x03F0_0080 (crossing two pages) and read them back.
    - Write at offset 0x03F0_0008 → `NotAligned`. Length 24 → `NotAligned`. Offset `SIZE` → `OutOfBounds`.
    - With the D-cache on: read `mapped()` (caching it), erase, then `mapped()` reads 0xFF.
    - Program the time for a 4 KB erase and print it.
- [ ] **Step 2: Run; see them fail.**
- [ ] **Step 3: Implement.**
  - The map, profiles, `OspiFlash` and the trait impls.
  - Map read setup: CMCFG for 1S FAST_READ4B (MX 0x0C00, latency 8; S28 0x0B00 with ADRBYT through a 4-byte EN4BA B7 sent at `new`, both volatile).
  - ADDSIZE 4, ADDRPEN 0xFF / ADDRPCD 0x00 so A[31:24] is 0 (the address field is ambiguous otherwise, 44.2.1.4). PREEN on.
- [ ] **Step 4: Run.** Host tests and `ospi_flash` → `Test OK`; re-run `ospi_id`.
- [ ] **Step 5: Commit** "embassy-ra: ospi flash profiles, program and erase in 1s".

### Task 4: octal DDR, DS calibration, recovery

**Files:** Modify `ospi.rs`, `ospi/flash.rs`. Test `tests/ra/src/bin/ospi_d8.rs`, `tests/ra/src/bin/ospi_recover.rs`; host tests.

**Interfaces:**
- Consumes: Task 3's `FlashDevice`, `OspiFlash`.
- Produces:
  - `pub fn OspiFlash::enter_d8(&mut self, cal: Calibration) -> Result<(), Error>`.
  - `pub fn exit_d8(&mut self) -> Result<(), Error>`: hardware reset if the pin was given, otherwise in-band reset (ResetEnable + Reset in 8D, then the 1S configuration).
  - `pub fn protocol(&self) -> Protocol`.
  - `pub struct Calibration { pub pattern_offset: u32 /* a WRITE_SIZE-aligned flash offset the driver may program */ }`.
  - `pub(crate) fn ddrsmpex(sclk: Hertz, t_ckdqs_ns: u32, vcc_3v: bool) -> u8`: the smallest n with tPERIOD × (1 + n) − 8.5 ns (or − 12.5 ns at 1.8 V) ≥ t_ckdqs (Table 62.64).
  - `pub(crate) fn pick_ds_shift(pass: u32) -> Option<u8>`: the middle of the longest run of 1s in CASTTCSn.
- **enter_d8:**
  1. Send the profile's `enter_d8` steps in 1S.
  2. Switch the controller: communication stop, PRTMD 0x3FF, FFMT 01, OCTACLK for `max_sclk_d8`, OEASTEX/CSASTEX per Table 62.64's conditions, DDRSMPEX.
  3. Check RDID in 8D (the first byte must be `D::ID[0]`; print the bytes the part returns as pairs).
  4. Calibrate:
     - If the 16-byte pattern isn't at `pattern_offset`, erase that sector and program it in 8D.
     - Then CANOWR = 1, CASFTSTA 0, CASFTEND 31, CAEN = 1.
     - Wait for CASUCC or CAFAIL. On success clear CAEN, then set DSSFTCS to `pick_ds_shift(CASTTCS)`.
     - On failure clear CAEN, exit to 1S, and return `Err(Calibration)`.
     - The pattern is chosen so that no byte pair repeats.
  5. Set the map read to 8D (MX EE11, S28 EEEE, latency `d8_latency()`).
- **Recovery** in `OspiFlash::new`:
  - If a reset pin is given, `reset_device()`.
  - If not, send the profile's reset in 8D (ResetEnable/Reset), then in 1S, then wait for the reset recovery time.
  - Then RDID in 1S.

- [ ] **Step 1: Write the failing tests.**
  - Host tests:
    - `pick_ds_shift(0b0000_0000_0011_1111_1100_0000_0000_0000)` → `Some(17)`.
    - `pick_ds_shift(0)` → `None`.
    - Two runs → the middle of the longer one.
    - `ddrsmpex(Hertz(83_333_333), 7, true)` → 1.
    - `ddrsmpex(Hertz(133_333_333), 6, true)` → 1 (the manual's example).
  - Hardware test `ospi_d8`:
    - `enter_d8(Calibration { pattern_offset: 0x03FF_F000 })` → Ok, with SCLK 83.3 MHz.
    - Print CASTTCS1 and the chosen shift; at least 3 passing shifts.
    - RDSR in 8D shows WIP = 0.
    - Erase 4 KB at 0x03F1_0000, program 4096 bytes of a counter pattern in 8D, read back through `read()` and `mapped()` → equal.
    - Cross-mode: data programmed in 1S at 0x03F0_0000 by `ospi_flash` (re-programmed here first) reads back in 8D either equal or pair-swapped. The test prints which; the README states the result.
    - `exit_d8()`, then RDID in 1S → C2 86 3A.
  - Hardware test `ospi_recover`:
    - `enter_d8`, then `core::mem::forget` the flash (the part stays in 8D).
    - Build a new `Ospi` **without** the reset pin (P106 stays a GPIO input, released) → `OspiFlash::new` → Ok with the right ID.
    - The same again with the reset pin.
    - A forced wrong profile (`S28hl512t` on the EK) → `Err(WrongId([0xC2, 0x86, 0x3A]))` and no command beyond reset and RDID sent (the part is still erased where it was).
- [ ] **Step 2: Run; see them fail.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run.** Host tests, `ospi_d8`, `ospi_recover` → `Test OK`; re-run `ospi_flash`, `ospi_id`.
- [ ] **Step 5: Commit** "embassy-ra: ospi octal ddr with ds calibration, recovery".

### Task 5: XIP

**Files:** Modify `ospi/flash.rs` (cache maintenance helpers if not already complete). Test `tests/ra/src/bin/ospi_xip.rs`.

**Interfaces:**
- Consumes: `OspiFlash::{mapped, write, erase, enter_d8, exit_d8}`.
- Produces: `pub fn OspiFlash::map_addr(&self, offset: u32) -> u32`. It is documented for executing code: Thumb functions are called at `map_addr(off) | 1`. The region is Normal, cacheable and executable under the default memory map; no MPU change is needed.
- XIP here means executing code through the memory map. The controller's XiP mode (44.3.3.6), which drops the command from later reads, is not used: neither profile documents an XiP enter code. This is recorded as a ruling.

- [ ] **Step 1: Write the failing test** `ospi_xip`:
  - In 1S and then in 8D:
    - Erase 4 KB at 0x03F2_0000.
    - Program the 16-byte Thumb sequence `adds r0, r0, #1; bx lr` (`0x1C40, 0x4770`, padded with `0xBF00` NOPs).
    - Call it through `extern "C" fn(u32) -> u32` at `map_addr | 1`: `f(41) == 42`.
    - Erase and program `lsls r0, r0, #1; bx lr` (`0x0040, 0x4770`, padded): the same call now returns 82. That proves the I-cache, D-cache and prefetch buffer were all invalidated.
  - Throughput: read 64 KB through `mapped()` with the D-cache off. Print MB/s in 1S and 8D, and assert 8D ≥ 8 × 1S.
- [ ] **Step 2: Run; see it fail** (no `map_addr`).
- [ ] **Step 3: Implement** `map_addr`. If 82 isn't returned, fix the coherence order in Task 3's post-write maintenance.
- [ ] **Step 4: Run** `ospi_xip` → `Test OK`; re-run `ospi_flash`, `ospi_d8`.
- [ ] **Step 5: Commit** "embassy-ra: ospi xip".

### Task 6: async program and erase

**Files:** Modify `ospi.rs` (interrupt handler, periodic poll), `ospi/flash.rs` (async traits). Test `tests/ra/src/bin/ospi_async.rs`. Modify `embassy-ra/README.md` (OSPI section).

**Interfaces:**
- Consumes: Tasks 2–5.
- Produces:
  - `pub struct InterruptHandler` for OSPI0_CMP (event 0x0BC) and OSPI0_ERR (0x0BB), bound with `bind_interrupts!` to two slots.
  - `Ospi::new_async(…, irq: impl Binding<Cmp, InterruptHandler> + Binding<Err, InterruptHandler>, …)`.
  - `OspiFlash` implements `embedded_storage_async::nor_flash::{ReadNorFlash, NorFlash}` when built from an async `Ospi`.
- **Async busy wait:** a periodic-mode status poll (44.3.2.2).
  - Configuration: buffer 0 = ReadStatus; PEREXP 0; PERMSK masking all but the busy bit (8D: the padding byte too); PERITV for about 10 µs; PERREP the largest.
  - CMDCMP wakes the future. PERTO restarts the poll until the profile's maximum time, measured with `embassy_time::Instant`; past it, `Error::Timeout`.
  - Then check the error bits with one manual RDSR.
- **Dropped future:** an `OnDrop` clears TRREQ, and the flash records `busy_unknown = true`. The next operation (blocking or async) first polls status until idle, bounded by `T_ERASE_MAX_US`.

- [ ] **Step 1: Write the failing test** `ospi_async`:
  - Erase the 64 KB at 0x03F3_0000 asynchronously (four 4 KB erases on MX) while a second task increments a counter every 100 µs.
  - The counter advances ≥ 50 % of the elapsed ticks, which means the executor wasn't blocked.
  - The erase finishes Ok, and the range reads 0xFF.
  - Program 4 KB asynchronously and read it back.
  - Start an async erase, poll it once, drop it. An immediate blocking `read` returns correct data, because it waited for the part. The sector reads 0xFF afterwards.
  - Repeat the async erase in 8D.
- [ ] **Step 2: Run; see it fail.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run** `ospi_async` → `Test OK`. Then the full suite:
  - every single-core and dual-core test;
  - the six `ospi_*` tests;
  - host tests;
  - examples;
  - the feature builds (including `pkg-bga169`).
- [ ] **Step 5: README and commit.**
  - Add an OSPI section to the README: pins, the CS1-on-the-EK note, protocols, profiles, the cross-mode byte order seen on hardware, the never-written OTP/NV list, and the test region.
  - Commit "embassy-ra: ospi async program and erase".

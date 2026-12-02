# embassy-ra Milestone 7: SDRAM — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The RA8M2's SDRAM controller (SDRAMC) brings up 16- or 32-bit SDRAM at 0x6800_0000 from a datasheet-level configuration, clocked from BCLKA at up to 133 MHz. It ships with an IS42S16320F profile, so Rose's two chips (128 MB, 32-bit) work as configured.

**Architecture:**
- ra-data gains the `BUS` block, whose SDRAMC registers the SVD lists without fields; their fields are added from the manual.
- `rcc` gains BCLKA (the asynchronous external bus clock) and selects it for SDCLK.
- `sdram` turns a geometry plus nanosecond timings into register values with pure, host-tested functions, then runs the manual's initialization sequence (Fig 15.48).
- `Sdram::new` returns a handle that owns the region and offers self-refresh.
- The EK-RA8M2 has no SDRAM. A board test brings the controller up with no memory attached. A Rose bring-up test is written now and runs later on Rose.

**Tech Stack:** Rust (no_std), ra-data transforms, probe-rs board tests on the EK-RA8M2.

**Spec:** `docs/superpowers/specs/2026-12-01-embassy-ra-design.md` — Memory row of the scope table ("SDRAM controller"), memory map ("SDRAM at 0x6800_0000"), "Left to the builder" (the EK has no SDRAM; reviewed against the manual until hardware exists), milestone 7.

**Branch:** `ra/m7-sdram`, from `ra/pac-fields`.

## Decisions (Kate, 2026-12-02)

- **Configuration:** generic, plus an IS42S16320F profile for one chip on a 16-bit bus and two chips on a 32-bit bus.
- **Testing:**
  - host tests pin every register value;
  - an EK board test brings the controller up with no memory;
  - a Rose bring-up test is written but not run.
- **Clock:** SDCLK from BCLKA, up to 133 MHz. Under `pll_1ghz_sdram`, BCLKA = PLL1R (PLL1 VCO 2000 MHz / 3 = 666.67 MHz) / 5 = 133.33 MHz.
- **Init:** a runtime handle after `init_primary`. Linker sections in SDRAM, which need a pre-main hook, come later.

## Global Constraints

- **Everything from milestones 1–6 and the PAC-fields plan holds:**
  - MIT OR Apache-2.0; never open `ra-hal` / `ra-metapac`; Secure only.
  - Commit messages short and lowercase, no co-author lines; never push.
  - Cite manual sections.
  - Each task runs its own tests; the full suite runs at the end.
  - One final review whose findings are all fixed, Minors included.
- **Registers go through PAC fields.** `scripts/raw-regs.sh` must stay at exit 0. Whole-register values come from small functions pinned by host tests.
- **Manual:** `~/Skyline/ra8m2_som/docs/reference/mcu/ra8m2-group-users-manual-hardware/`:
  - ch21 is section 15 (SDRAMC registers 15.3.11–15.3.22, operation 15.6, setting procedure Fig 15.48, self-refresh Fig 15.49, address multiplexing Table 15.36, connections Tables 15.37–15.38);
  - ch15 is section 9 (BCKCR 9.2.12, SDCKOCR 9.2.32, BCKADIVCR 9.2.58, BCKACR 9.2.62 with its switching procedure, clock limits Table 9.2: BCLKA ≤ 133 MHz).
- **Datasheet:** `~/Skyline/ra8m2_som/docs/reference/memory/IS42S16320F_IS45S16320F.md`. IS42S16320F is 32M × 16: 13 row bits, 10 column bits, 4 banks, 8192 refreshes per 64 ms. Take its timings for the -6 and -7 grades from the AC table.
- **Rose's wiring** (`~/Skyline/ra8m2_som/pinmap/allocation.py`): SDRAM A0–A12 and BA0/1 on MCU A2–A16; DQ0–31; DQM0–3; SDCLK PA15, CKE PA06, RAS PA10, CAS PA09, WE PA08, SDCS P813.
- **Pins:** every SDRAM function sits on exactly one pin (PSEL 11, `data/chips/R7KA8M2JF-pinfunctions.yaml`). SDRAM data is DQ0–31, not the D0–31 of the CS areas.

## Review Focus

1. **SDRAM touched while access is off or in self-refresh** (EXENB = 0): a bus fault in the caller. Expected: the API makes it impossible in safe code. The memory slice borrows the `Sdram`, and `enter_self_refresh` takes `&mut self` and returns a guard. Test: Task 4's compile-time borrow test (a doc-test with `compile_fail`) and the controller-only board test's self-refresh round trip.
2. **A configuration too fast for the part at the actual SDCLK** (CAS latency over 3, a timing over its field's range): silent data corruption on the board. Expected: `Sdram::new` returns an error naming the field, and the config functions never round a timing down. Test: Task 3's `sdram_timing_limits`.
3. **Refresh interval rounding** at the actual SDCLK: refreshing even slightly too slowly loses data intermittently. Expected: the refresh count is rounded down, so the interval never exceeds tREF / rows. Test: Task 3's `refresh_rounds_down` at 133.33, 125 and 100 MHz.
4. **BCLKA reprogrammed under a live SDRAM:** `apply()` runs again with SDRAM access on, say after a CPU0-only reset with the controller still running. A switch stops SDCLK (9.2.62 step 1) and drops refresh. Expected: `apply()` leaves BCLKA alone when it already has the wanted source and divider (as PLL2 is kept), and refuses (panics with a message) to change it while SDCCR.EXENB is 1, as `set_usbclk` refuses while USBHS runs. Test: Task 2's host test `no_bclka_switch_while_sdram_on` (the decision function `may_switch_bclka`), and Task 4's board test checking that `may_switch_bclka(sdram_enabled())` is false with the SDRAM up.
5. **DMA or the other core reading SDRAM** through stale D-cache lines. The region is Normal write-back cacheable in the default map (0x6000_0000–0x7FFF_FFFF, Armv8-M "external RAM"). Expected: DMA to and from SDRAM uses the existing `dma` cache maintenance, and the README says SDRAM is cacheable. Test: Rose bring-up test, DMA copy SRAM → SDRAM → SRAM with the D-cache on.

---

### Task 1: ra-data BUS block, SDRAM pins and peripheral

**Files:**
- Modify (ra-data):
  - `ra-data-gen/src/extract.rs`: BLOCKS gains `("BUS", "bus_v1")`.
  - `data/transforms/bus.yaml` (new): one `!Add` fieldset per SDRAMC register, plus `!ModifyRegisters` to attach it. Registers and fields per 15.3.11–15.3.22, in the SVD's offsets and widths: SDCCR 0xC00, SDCMOD 0xC01, SDAMOD 0xC02, SDSELF 0xC10, SDRFCR 0xC14 (16-bit), SDRFEN 0xC16, SDICR 0xC20, SDIR 0xC24 (16-bit), SDADR 0xC40, SDTR 0xC44 (32-bit), SDMOD 0xC48 (16-bit), SDSR 0xC50.
  - `metapac-check/src/lib.rs`; regenerate.
- Modify (embassy): `embassy-ra/build.rs` and `embassy-ra/src/sdram/pins.rs` (new): generated pin traits for the SDRAM functions, and `Pins16` / `Pins32`.

**Interfaces:**
- Produces:
  - `pac::BUS` with typed SDRAMC registers.
  - The peripheral singleton `peripherals::SDRAM` and its claim index `peripheral_index::SDRAM`.
  - `sdram::Pins32<'d>`: fields `a2`..`a16`, `dq0`..`dq31`, `dqm0`..`dqm3`, `sdclk`, `cke`, `sdcs`, `ras`, `cas`, `we`, each `Peri<'d, impl …Pin>`. The address range follows Tables 15.37–15.38 for 13 row bits and 4 banks on a 32-bit bus; Rose uses the same A2–A16.
  - `sdram::Pins16<'d>`: the same for a 16-bit bus, with that bus's address range from Table 15.37, `dq0`..`dq15` and `dqm0`/`dqm1`.

- [ ] **Step 1: Write the failing metapac-check test `sdram_registers`.**
  - `pac::BUS.sdccr().as_ptr()` is 0x4000_3C00; `sdtr()` is 0x4000_3C44; `sdsr()` is 0x4000_3C50.
  - Set every field of `Sdtr` to all ones and assert the mask equals the manual's bit ranges for CL, WR, RP, RCD and RAS (15.3.20).
  - Do the same for `Sdrfcr` (RFC, REFW), `Sdir` (ARFI, ARFC, PRC), `Sdadr` (MXC), `Sdccr` (EXENB, BSIZE), `Sdicr` (INIRQ), `Sdsr` (each status flag), `Sdmod` (MR) and `Sdself` (SFEN), each against 15.3.x.
- [ ] **Step 2: Run, watch it fail** (`cd ~/GitHub/ra-data/metapac-check && cargo test`). Expected: `BUS` not found.
- [ ] **Step 3: Add the block and transforms; regenerate.** Expected: metapac-check all pass.
- [ ] **Step 4: Pin traits and pin structs, test first.**
  - Write a host test, `pins32_follow_the_manual`: the generated `PINS32_ADDRESS` table (the A functions `Pins32` takes) equals A2..=A16, and each SDRAM function maps to one pin (A2 → PA03 … per Rose's `allocation.py`; SDCLK → PA15).
  - Implement the build.rs generation from `data/chips/R7KA8M2JF-pinfunctions.yaml`, PSEL 11.
  - Expected: the test passes; `cargo build --release --bins` in `tests/ra` passes with no new warnings.
- [ ] **Step 5: Commit** `ra-data: bus block with sdramc fields` and `embassy-ra: sdram pins and peripheral`.

### Task 2: BCLKA and SDCLK

**Files:**
- Modify: `src/rcc/plan.rs`, `src/rcc/values.rs`, `src/rcc/ra8m2.rs`, `src/rcc/mod.rs`.
- Test: `tests/ra/src/bin/clocks_bclka.rs` (new).

**Interfaces:**
- Produces:
  - `rcc::Bclka { src: BclkaSrc, div: BclkaDiv }`. `BclkaSrc` is one of `Moco`, `Pll1P`, `Pll2P`, `Pll1Q`, `Pll1R`, `Pll2Q`, `Pll2R`, with the 9.2.62 codes. `BclkaDiv` is one of `/1 /2 /3 /4 /5 /6 /8 /10 /16 /32`, with the 9.2.58 codes.
  - `Config::bclka: Option<Bclka>`.
  - `Clocks::bclka: Hertz` (0 when off).
  - `ConfigError::BclkaTooFast` (over 133 MHz, Table 9.2) and `ConfigError::BclkaSourceOff`.
  - `Config::pll_1ghz_sdram(mosc: Hertz)`: `pll_1ghz` with PLL1 R = /3 and `bclka = Some(Pll1R / 5)`, so 133.33 MHz.
  - `rcc::sdclk() -> Hertz`: BCLKA if it's selected, else BCLK.
  - `pub(crate) fn rcc::set_sdclk(on: bool)`: SDCKOCR.SDCKOEN.
  - BCLKA is applied in `apply()` by the 9.2.62 procedure: SDCKOEN and EBCKOEN 0 if leaving 1/n; SREQ; wait SRDY; EBCKASEL 0 if leaving 1/n; write the settings with EBCKASEL = 1; SREQ 0; wait SRDY 0. Its values go through `values.rs` functions.
  - `pub(crate) fn may_switch_bclka(sdram_enabled: bool) -> bool`, a pure function: refuse while SDRAM access is on (Review Focus 4).

- [ ] **Step 1: Failing host tests.**
  - `pll_1ghz_sdram_plans_133mhz`: `plan(&Config::pll_1ghz_sdram(Hertz::mhz(24)))` gives `bclka == Hertz(133_333_333)`, and `pll1r == Hertz(666_666_666)`.
  - `bclka_limits`: PLL1R/3 (222 MHz) gives `Err(BclkaTooFast)`; `Pll2Q` with PLL2 off gives `Err(BclkaSourceOff)`.
  - `bclka_values`: BCKACR / BCKADIVCR / BCKCR values for Pll1R/5 equal 9.2.62 / 9.2.58 / 9.2.12 written out as literals (BCKACKSEL 1000, BCKACKDIV for /5, EBCKASEL 1).
  - `no_bclka_switch_while_sdram_on`.
- [ ] **Step 2: Run**: `cargo test --features r7ka8m2jf --target x86_64-unknown-linux-gnu --lib rcc`. Expected: fail (missing items).
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Host tests pass. Board test `clocks_bclka` (new).**
  - Under `pll_1ghz_sdram`, BCKACR.BCKACKSEL reads 1000, BCKADIVCR the /5 code, BCKCR.EBCKASEL 1, and `rcc::sdclk() == 133_333_333`.
  - Also run `clocks`, `clocks_from_running_pll`, `ospi_id` (PLL1 users) and `usb_clocks`. Expected: `Test OK` for all.
- [ ] **Step 5: Commit** `embassy-ra: bclka and sdclk`.

### Task 3: SDRAM configuration to register values

**Files:** Create `src/sdram/config.rs`; `src/sdram/mod.rs` (module, re-exports).

**Interfaces:**
- Produces:
  - `pub struct Geometry { row_bits: u8, col_bits: u8, banks: u8, bus: BusWidth }`, with `BusWidth::{B16, B32}` (the 8-bit SDCCR.BSIZE value isn't offered).
  - `pub struct Timing`, in ns or clocks as the datasheet gives them: `cas_latency: u8` (clocks, 2 or 3), `t_rcd_ns`, `t_rp_ns`, `t_ras_ns`, `t_wr_ns` (or `t_wr_clocks`, whichever the datasheet states for the grade), `t_rc_ns`, `refresh_ms: u32`, `refresh_rows: u32`.
  - `pub struct Config { geometry: Geometry, timing: Timing }`, with `Config::is42s16320f(grade: Grade, bus: BusWidth)` and `Grade::{G6, G7}`.
  - `pub enum ConfigError { CasLatency, TooFast(&'static str), Geometry }`.
  - `pub(crate) struct Registers { sdccr, sdtr, sdrfcr, sdir, sdadr, sdmod }` (PAC types).
  - `pub(crate) fn registers(c: &Config, sdclk: Hertz) -> Result<Registers, ConfigError>`.
  - Rules:
    - each timing in clocks is ⌈ns × f⌉, never rounded down, and must fit its SDTR field (15.3.20), else `TooFast(field)`;
    - SDRFCR.RFC is ⌊refresh_ms / refresh_rows × f⌋ − 1 per 15.3.15 (rounded down: refresh never slower than the datasheet);
    - SDIR's ARFC/ARFI/PRC are from 15.3.18 and the datasheet's power-up sequence (8 auto-refreshes);
    - SDMOD is the JEDEC mode register: burst length 1 (the SDRAMC issues single accesses, 15.6.4), sequential, CL, single-location write;
    - SDADR.MXC is from Table 15.36 for `col_bits` and the bus width;
    - SDCCR.BSIZE is from the bus width.

- [ ] **Step 1: Failing host tests in `config.rs`.**
  - `is42s16320f_at_133mhz`: `registers(&Config::is42s16320f(G6, B32), Hertz(133_333_333))` gives the expected `sdtr.0`, `sdrfcr.0`, `sdir.0`, `sdadr.0`, `sdmod.0`, `sdccr.0` literals. Compute them by hand from the datasheet's -6 timings and the manual's field definitions, and write each one's derivation in a comment.
  - The same at 125 MHz (BCLK), and for G7.
  - `sdram_timing_limits`: G7 at 166 MHz (`TooFast`), `cas_latency: 4` (`CasLatency`), `col_bits: 12` (`Geometry`).
  - `refresh_rounds_down`: at 133.33, 125 and 100 MHz, (RFC + 1) / f ≤ 64 ms / 8192 and (RFC + 2) / f > 64 ms / 8192.
- [ ] **Step 2: Run, watch them fail.**
- [ ] **Step 3: Implement `registers`.**
- [ ] **Step 4: Run.** Expected: pass; `scripts/raw-regs.sh src/sdram` exit 0.
- [ ] **Step 5: Commit** `embassy-ra: sdram configuration`.

### Task 4: the driver, and the controller-only board test

**Files:** `src/sdram/mod.rs`; Test: `tests/ra/src/bin/sdram_controller.rs` (new); `embassy-ra/README.md` (an SDRAM section).

**Interfaces:**
- Consumes: Tasks 1–3.
- Produces:
  - `Sdram::new_32bit(peri: Peri<'d, SDRAM>, pins: Pins32<'d>, config: Config) -> Result<Sdram<'d>, Error>` and `Sdram::new_16bit(…Pins16…)`. They:
    - claim the peripheral;
    - route the pins (PSEL 11, high-speed drive);
    - read `rcc::sdclk()`;
    - turn SDCLK on;
    - run Fig 15.48 in order.
  - Fig 15.48: SDIR; for 32-bit, SDCCR.BSIZE + EXENB; SDICR.INIRQ, then wait INIRQ = 0 (bounded); EXENB 0; SDSR all 0; SDMOD; SDTR; SDADR; SDRFCR; SDRFEN.RFEN; EXENB 1; read SDCCR back with a DSB (note 2).
  - `pub fn size(&self) -> usize` and `pub fn memory(&mut self) -> &mut [u32]` (0x6800_0000, size / 4 words; the borrow ties every access to the enabled state).
  - `pub fn enter_self_refresh(&mut self) -> SelfRefresh<'_, 'd>` (Fig 15.49: EXENB 0 and confirm, SDSELF.SFEN 1), whose `Drop` exits (SFEN 0, wait per Fig 15.49, EXENB 1).
  - `Drop for Sdram`: access off, refresh off, SDCLK off, claim released.
  - `pub(crate) fn sdram_enabled() -> bool`, which Task 2's BCLKA switch consults.
  - Test hook `#[cfg(feature = "_test")] Sdram::__test_new_without_pins(peri, config)`: the same sequence with no pins routed.

- [ ] **Step 1: Failing host tests.**
  - `init_order`: the driver builds its sequence as a list of `Step` values, a pure function of `Registers`. Assert it equals Fig 15.48's order for 32-bit and that 16-bit skips the BSIZE/EXENB pair (note 1).
  - A `compile_fail` doc-test: holding `memory()` across `enter_self_refresh()` doesn't compile.
- [ ] **Step 2: Run, watch them fail.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Board test `sdram_controller`** on the EK (no SDRAM, no pins).
  - It runs under `pll_1ghz_sdram` and uses `__test_new_without_pins` with `Config::is42s16320f(G6, B32)`.
  - Assert: INIRQ cleared within the bound; SDRFEN.RFEN 1; SDCCR.EXENB 1; SDSR 0.
  - Self-refresh round trip: `enter_self_refresh()`, then SDSELF.SFEN 1 and EXENB 0; drop, then SFEN 0 and EXENB 1.
  - With the SDRAM enabled, `may_switch_bclka(sdram_enabled())` is false.
  - Drop: SDCKOEN 0. The test never touches 0x6800_0000.
  - Expected: `Test OK`. Also run `clocks_bclka` and `gpio` (PSEL routing unchanged).
- [ ] **Step 5: Commit** `embassy-ra: sdram driver`.

### Task 5: the Rose bring-up test, README, full suite

**Files:**
- `tests/ra/src/bin/sdram_rose.rs` (new): built but not run on the EK.
- `tests/ra/README.md` (or the tests section of `embassy-ra/README.md`): how to run it on Rose.
- `embassy-ra/README.md`.

- [ ] **Step 1: Write `sdram_rose`**, for two IS42S16320F on a 32-bit bus with `Pins32` on Rose's pins:
  - Data patterns over all 128 MB: address-in-address, walking ones on DQ0–31, and inverted (each region verified after the whole is written).
  - Byte, halfword and word writes, each checking that DQM masks the neighbours.
  - Self-refresh for 1 s, then the contents re-verified.
  - A DMA copy SRAM → SDRAM → SRAM with the D-cache on (Review Focus 5).
  - Throughput (word copy MB/s) logged.
  - Expected now: it builds (`cargo build --release --bin sdram_rose`). It is listed as "Rose only" in the test notes and skipped by the full-suite runner.
- [ ] **Step 2: README.** An SDRAM section covering:
  - `Config::pll_1ghz_sdram`;
  - `Sdram::new_32bit(p.SDRAM, Pins32 { … }, sdram::Config::is42s16320f(Grade::G6, BusWidth::B32))`;
  - `memory()` and self-refresh;
  - SDRAM is cacheable (default map), so DMA uses the existing cache maintenance;
  - status: controller tested on the EK, memory untested until Rose.
- [ ] **Step 3: Full suite:**
  - host tests and metapac-check;
  - every board test except `sdram_rose`;
  - the USB pairs;
  - `scripts/raw-regs.sh` exit 0.

  Expected: all pass.
- [ ] **Step 4: Commit** `embassy-ra: sdram rose bring-up test, readme`.

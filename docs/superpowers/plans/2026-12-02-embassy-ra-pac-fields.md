# embassy-ra: Registers Through PAC Fields — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Every embassy-ra driver reads and writes Renesas peripheral registers through the PAC's typed field accessors. No hand-written bit constants, no `.0` raw values, no addresses computed by offset. The board behaves exactly as before.

**Architecture:**
- **ra-data first (Task 1).** The generator drops the SVD's numeral-only enums for every block, as `usbfs.yaml`/`usbhs.yaml` already do for USB, so fields become bools and integers. Transforms then add the registers the drivers currently reach by offset.
- **Then the drivers, one group per task.** Each task converts one group of drivers:
  - `write_value(R(CONST))` becomes `write(|w| …)`.
  - `modify(|v| v.0 |= C)` becomes `modify(|w| w.set_x(true))`.
  - `read().0 & C` becomes `read().x()`.
- **A grep gate.** `scripts/raw-regs.sh` lists what's left. It is each task's failing check before the conversion and its passing check after. The existing board tests show behaviour is unchanged.
- **The pattern** is the USB conversion: ra-data `1ad916f` and embassy `e28271371`.

**Tech Stack:** Rust (no_std), chiptool transforms in `~/GitHub/ra-data`, the generated `renesas-ra-metapac`, probe-rs board tests on the EK-RA8M2.

**Spec:** `docs/superpowers/specs/2026-12-01-embassy-ra-design.md`, goal 2 ("A generated register crate covering every RA part whose SVD we ingest") and the anti-goals. Not a spec milestone: Kate asked for it on 2026-12-02 ("why are we using hardcoded registers instead of the SVD/PAC?" → "Fix USB now, HAL-wide later").

**Branch:** `ra/pac-fields`, from `ra/m6-usb` once milestone 6's final review is fixed and its branch is finished. ra-data commits go on its current branch, as before.

## Global Constraints

- **Everything from milestones 1–6 holds:**
  - MIT OR Apache-2.0. Never open `ra-hal` / `ra-metapac`. Secure only.
  - Commit messages short and lowercase, no co-author lines. Never push.
  - Cite manual sections. No allocation, locks or blocking in interrupt handlers.
  - Each task runs its own tests; the full suite runs at the end.
  - One final review whose findings are all fixed, Minors included.
- **Behaviour-preserving:** no driver API, timing or register value changes, except `shared::modify_mstp`'s signature (Task 2).
- **Same values on the wire.**
  - Every whole-register write must put the same value in the register that the old constant expression did. That includes reserved bits the manual says to write as 1.
  - Every read-modify-write must touch the same bits.
  - `write(|w| …)` starts from 0, as `write_value(R(0 | …))` did. `modify` keeps the other bits, as `.0 |=` did. Translate each one like for like.
- **Write-0-to-clear status registers:**
  - Examples: USB INTSTS0, I2C ICSR2, SSIE SSISR, DMAC DMSTS, OSPI COMSTT/INTS; check each register's manual note.
  - A clear writes 1 to every flag it isn't clearing. With the PAC that is `write(|w| { w.set_other(true); … })` or `write_value(R(!mask))`, never a bare `write(|w| w.set_flag(false))`, which clears every flag.
  - Comment the register's clear rule at each site.
- **Cross-core registers stay under `shared::with_register_lock`:** MSTPCRx, PFS/PWPR and PCNTR1.
- **Out of scope; these keep their addresses:**
  - Arm core registers, which aren't in Renesas's SVD: `cache.rs`, `mpu.rs`, MSCR in `rcc/ra8m2.rs`.
  - Flash-resident data, which isn't registers: MCUVER (`rcc/ra8m2.rs`), TSCDR/TSCDR2 (`adc.rs`).
  - Each keeps its site marked `// raw-reg: <reason>`.
- **Manual:** `~/Skyline/ra8m2_som/docs/reference/mcu/ra8m2-group-users-manual-hardware/`.
- **Tests:**
  - Host: `cargo test --features r7ka8m2jf --target x86_64-unknown-linux-gnu --lib` in `embassy-ra`.
  - Board: `cargo run --release --bin X` in `tests/ra`, or `./run-dual.sh X` for `dual_*`, or `./run-usb.sh X X` for USB → `Test OK`.
  - ra-data: `cargo test` in `metapac-check`.
  - zsh doesn't split unquoted variables: loop over board tests with `for t in a b c; do …; done`.

## Review Focus

1. **A write-0-to-clear register cleared with a PAC `write` that starts from 0.** That clears every pending flag and loses events: a missed I2C NACK, an SSIE error never seen, a DMA end lost. Expected: only the intended flag clears. Tests: `i2c_nack`, `ssie_errors`, `dma_cancel` and `dma_chunk_events` in their tasks, plus the per-site comment the constraints require.
2. **A whole-register write that loses a reserved "write 1" bit, or a multi-bit field written through a setter whose width the SVD gets wrong.** The value is masked silently, so a clock divider, PLL multiplier or SPI bit-rate register ends up off. Expected: identical register values. Test: each task's step "pin the values". A host test builds each converted whole-register value from a fixed input and asserts it equals the old literal. Task 1's metapac-check covers the widths of every multi-bit field the HAL writes.
3. **A cross-core read-modify-write moved outside the register lock** (`modify` on MSTPCRx, PFS, PCNTR1). This shows up as rare corruption when both cores start peripherals. Tests: `dual_rmw_race`, `dual_pcntr_race`, `dual_claim` in Tasks 2 and 3.
4. **Slower hot paths:** FIFO loops, interrupt handlers and the time driver. Expected: no measurable change. Tests: `spi_rate`, `ssie_stream`, the USB throughput check (FS ≥ 0.3 MB/s, HS ≥ 9.1 MB/s; last runs 0.91 and 28.7), `time_priority`.
5. **A transform that reshapes a block another driver already uses** (the enum drop touches all 26 blocks). Expected: everything still builds and passes. Test: Task 1 builds every test binary and runs the host suite; the final task runs the full board suite.

---

### Task 1: ra-data shape fixes and the grep gate

**Files:**
- Modify (ra-data): `ra-data-gen/src/extract.rs`. After each block's transforms, drop every enum whose variant names are all binary or hex numerals (`'0'`, `'01'`, `'0x00'`), keeping their descriptions in the fields' descriptions as `DeleteEnums{keep_desc}` does. Add a unit test.
- Modify (ra-data): `data/transforms/icu.yaml` (new): `DELSRm` at 0x280 becomes array `DELSR`, len 8, stride 4.
- Modify (ra-data): `data/transforms/ipc.yaml` (new): `IPC{i}{STA,ISET,TXD,RXD,CLR}{j}` becomes a block array `CH`, len 4, stride 0x20, at 0xC0 (index `2·i + j`), with registers STA 0x0, ISET 0x4, TXD 0x8, RXD 0xC, CLR 0x10.
- Modify (ra-data): a `GPT_GTCLK` block with `GTCLKCR` (BPEN bit 0; manual 22.2.47) at 0x4032_3F10. Use whatever route the generator supports: a `BLOCKS` entry if the SVD peripheral has registers, otherwise an `!Add` of the block. Ledger the route.
- Remove: `usbfs.yaml`/`usbhs.yaml`'s own `DeleteEnums`, which the generator rule now covers.
- Modify (ra-data): `metapac-check/src/lib.rs`, then regenerate.
- Create (embassy): `embassy-ra/scripts/raw-regs.sh`.

**Interfaces:**
- Produces:
  - `pac::ICU.delsr(n)`.
  - `pac::IPC.ch(n)`, with `.sta()`, `.iset()`, `.txd()`, `.rxd()`, `.clr()`.
  - `pac::GPT_GTCLK.gtclkcr()`, with `set_bpen`.
  - Field setters as bools and integers in every block.
  - `scripts/raw-regs.sh [FILE…]`: prints each hand-written register access as `file:line: text` and exits 1 if there are any, 0 if none. With no arguments it checks `src/**/*.rs`.

- [ ] **Step 1: Write the failing metapac-check tests**
  - `no_numeral_enums`: a field from each of SYSC, SPI, SSIE, OSPI, DMAC, ICU, MSTP, IIC, ADC is plain.
    - `pac::mstp::regs::Mstpcrb(0)` with `set_mstpb11(true)` gives `.0 == 1 << 11`.
    - `pac::spi::regs::Spcr(0)` with `set_spe(true)` gives `.0 == 1`.
    - …one line per block, each a bool or integer setter.
  - `icu_delsr_array`: `pac::ICU.delsr(7).as_ptr()` equals `pac::ICU.as_ptr() + 0x280 + 28`.
  - `ipc_channels`: `pac::IPC.ch(2).sta().as_ptr()` equals IPC + 0x100, and `ch(3).clr()` equals IPC + 0x130.
  - `gtclk`: `pac::GPT_GTCLK.gtclkcr().as_ptr() as usize == 0x4032_3F10`.
  - `field_widths`: every multi-bit field the HAL writes has the manual's width, one assert per field: `Sckdivcr`'s dividers, the PLL `PLIDIV`/`PLLMUL` fields, `Spbr`, `Ssicr.CKDV`/`DWL`/`SWL`, `Dmtmd.DCTG`/`SZ`/`MD`, the OSPI calibration fields, and `Iccr2`. Set all ones and assert the mask matches the manual's bit range.

- [ ] **Step 2: Run, watch it fail.** `cd ~/GitHub/ra-data/metapac-check && cargo test`. Expected: compile errors, because `set_mstpb11` takes an enum and `delsr`, `ch` and `gpt_gtclk` don't exist yet.

- [ ] **Step 3: Implement the generator rule and the transforms; regenerate.** Run `cargo run -p ra-data-gen -- extract` and `generate`. Then check that `grep -c '^enum/' data/registers/*.yaml` is 0 for every block, or that each enum left has a real (non-numeral) variant name.

- [ ] **Step 4: Run.**
  - `metapac-check` all pass.
  - The generator's unit test passes.
  - In embassy: the host suite passes, and `cargo build --release --bins` in `tests/ra` builds with no new warnings. The HAL used no enums, so it still builds.

- [ ] **Step 5: Write `scripts/raw-regs.sh` and watch it list today's sites.**
  - Patterns:
    - `const [A-Z0-9_]+: u(8|16|32) = (1 <<|0b|0x)`
    - `\.0 (\||&)?=`
    - `read\(\)\.0`
    - `write_value\([^)]*\((!|0x|[A-Z_]{2,})`
    - `as \*(const|mut) u(8|16|32)`
    - `as_ptr\(\) as usize \+`
    - `read_volatile|write_volatile` on register addresses
  - Lines carrying `raw-reg:` are skipped.
  - Mark the out-of-scope sites now, one `// raw-reg: <reason>` each: `cache.rs`, `mpu.rs`, MSCR, MCUVER, TSCDR. Use one module-level marker comment where a whole file is out of scope, which the script honours for the whole file.
  - Expected: it lists sites in `rcc`, `shared`, `cpu`, `time_driver`, `elc`, `icu`, `gpio`, `ipc`, `dma`, `dtc`, `spi`, `i2c`, `adc`, `ssie`, `ospi` and `usb/mod.rs`, and exits 1.

- [ ] **Step 6: Commit.**
  - ra-data: `ra-data: numeral enums dropped everywhere, delsr and ipc arrays, gtclk`.
  - embassy: `embassy-ra: raw register gate script`.

### Task 2: system blocks — rcc, shared, cpu, time driver, elc, icu, usb's MSTP bits

**Files:**
- Modify: `src/rcc/ra8m2.rs`, `src/rcc/mod.rs`, `src/shared.rs`, `src/cpu.rs`, `src/time_driver.rs`, `src/elc.rs`, `src/icu.rs`, `src/usb/mod.rs`, `src/usb/hs.rs`.
- Modify: every `modify_mstp` caller (22 sites).

**Interfaces:**
- Consumes: Task 1's `pac::GPT_GTCLK` and plain MSTP fields.
- Produces:
  - `pub fn shared::modify_mstp<T: Copy>(reg: pac::common::Reg<T, pac::common::RW>, f: impl FnOnce(&mut T))`.
  - It runs `reg.modify(f)` under `with_register_lock`.
  - Callers write `modify_mstp(pac::MSTP.mstpcrb(), |w| w.set_mstpb11(false))`.
  - The `MstpReg` enum is removed. This is a public API change; ledger it.

- [ ] **Step 1: Baseline.** On the unconverted tree, run `clocks`, `clocks_dtcm_stack`, `clocks_from_running_pll`, `clocks_from_running_pll2`, `clocks_with_caches_on`, `timer`, `alarm_across_wrap`, `half_and_wrap`, `time_priority`, `peripherals_take`, `usb_clocks`, and `./run-dual.sh` for `dual_start`, `dual_time`, `dual_scache`, `dual_claim`, `dual_claim_dcache`, `dual_rmw_race`. Expected: all `Test OK`. Record this in the ledger.
- [ ] **Step 2: Gate RED.** `scripts/raw-regs.sh` on this task's files. Expected: lists sites, exit 1.
- [ ] **Step 3: Pin the values (host tests, written first).**
  - `rcc` already has plan tests. Add `register_values`: for `Config::default()` and `Config::pll_1ghz_usb(24 MHz)`, the values `ra8m2.rs` writes equal today's literals:
    - SCKDIVCR, SCKDIVCR2;
    - PLLCCR/PLLCCR2, PLL2CCR/PLL2CCR2;
    - OCTACKDIVCR, USBCKDIVCR, USBCKCR.
  - Compute the expected numbers by running today's code once and writing them in as literals.
  - This needs those values built by pure functions, e.g. `fn sckdivcr(plan) -> pac::sysc::regs::Sckdivcr`. Extract them as part of this step.
  - Expected: the tests compile and pass against the extracted functions while those still use the old constants. That is the baseline; it must stay green through Step 4.
- [ ] **Step 4: Convert.** Use PAC fields throughout; `gpt_sync_clock` uses `pac::GPT_GTCLK.gtclkcr()`. Key values such as PRCR's `0xA5` go through their key field (`set_prkey(0xA5)`), not a whole-register constant.
- [ ] **Step 5: Run.** Gate exits 0 on the files. Host suite. Every Step 1 board test → `Test OK`.
- [ ] **Step 6: Commit** `embassy-ra: system blocks through pac fields`.

### Task 3: gpio and ipc

**Files:** `src/gpio.rs`, `src/ipc.rs`.

**Interfaces:**
- Consumes: Task 1's `pac::IPC.ch(n)`.
- Ports:
  - `gpio` indexes a `const PORTS: [usize; N]` of `pac::PORTn.as_ptr()` instead of `PORT0 + n × stride`, and casts to `port_v1::Port`.
  - Port v1 and v2 differ only in EIDR versus EOSR/EORR, which gpio doesn't use.
  - Ledger this: the PAC has no port array across two block versions, and an address table is the honest form.

- [ ] **Step 1: Baseline.** `gpio`, `gpio_reset_state`, `pfs_relocked`, `ipc_recreate`, and `./run-dual.sh` for `dual_hello`, `dual_ipc`, `dual_ipc_overflow`, `dual_pcntr_race`, `dual_rmw_race`. Expected: `Test OK`; ledger it.
- [ ] **Step 2: Gate RED** on the two files.
- [ ] **Step 3: Pin the values.** Host test `pfs_values`: the PFS word for each pin mode gpio builds equals today's literal:
  - input with pull-up;
  - output high, at each drive strength;
  - open drain;
  - peripheral function with PSEL 19;
  - analog;
  - IRQ input (ISEL).

  Extract `fn pfs_value(...) -> pac::pfs::regs::Pfs` if needed.
- [ ] **Step 4: Convert.**
  - IPC goes through `pac::IPC.ch(2 * core as usize)`; the driver uses channel 0 of each destination, and STA's flags become fields.
  - Keep PCNTR1 and PFS read-modify-writes under the register lock.
- [ ] **Step 5: Run.** Gate 0, host suite, Step 1 tests.
- [ ] **Step 6: Commit** `embassy-ra: gpio and ipc through pac fields`.

### Task 4: dma and dtc

**Files:** `src/dma.rs`, `src/dtc.rs`.

**Interfaces:**
- Consumes: `pac::ICU.delsr(n)`.
- DMAC channels come from `const DMAC: [pac::dmac::Dmac; 8] = [pac::DMAC00, …, pac::DMAC07]`, replacing `DMAC00 + 0x40 × n`.

- [ ] **Step 1: Baseline.**
  - Single-core: every `dma_*` and `dtc_*` test, plus `spi_dma` (a DMA user).
  - `./run-dual.sh` for `dual_dma`, `dual_dma_event`, `dual_event_claim`.
  - Ledger the results.
- [ ] **Step 2: Gate RED.**
- [ ] **Step 3: Pin the values.** Host test `dmtmd_values`: the DMTMD/DMAMD word for each transfer the driver sets up equals today's literal:
  - memcpy at each element size;
  - peripheral-to-memory and memory-to-peripheral, repeat and normal;
  - chunked event mode.

  The same for the DTC transfer-information words.
- [ ] **Step 4: Convert.** DMSTS is write-0-to-clear (see the constraints).
- [ ] **Step 5: Run.** Gate 0, host suite, Step 1 tests.
- [ ] **Step 6: Commit** `embassy-ra: dma and dtc through pac fields`.

### Task 5: spi and i2c

**Files:** `src/spi.rs`, `src/i2c.rs`. Data-buffer pointer casts in `spi.rs` (bounce buffers) aren't registers: mark them `raw-reg: buffer`.

- [ ] **Step 1: Baseline.** Every `spi_*` and `i2c_*` test; ledger them, including `spi_rate`'s figure.
- [ ] **Step 2: Gate RED.**
- [ ] **Step 3: Pin the values.**
  - `spi_values`: SPCR, SPCMD0, SPDCR and SPBR for each mode (0–3), 8/16/32-bit, at 1 MHz and at the top rate.
  - `i2c_values`: ICMR1–3, ICFER, ICBRL/ICBRH at 100 kHz, 400 kHz and 1 MHz.
- [ ] **Step 4: Convert.**
  - ICSR2 is write-0-to-clear.
  - ICCR2's ST/SP/RS are requests: `modify` keeps the same bits as today.
- [ ] **Step 5: Run.** Gate 0, host suite, Step 1 tests; `spi_rate` within 2 % of the baseline.
- [ ] **Step 6: Commit** `embassy-ra: spi and i2c through pac fields`.

### Task 6: adc

**Files:** `src/adc.rs`.

- [ ] **Step 1: Baseline.** `adc_async`, `adc_diag`, `adc_pin`, `adc_temp`, `adc_vref`; ledger them.
- [ ] **Step 2: Gate RED.**
- [ ] **Step 3: Pin the values.** `adc_values`: the configuration words for a single pin read, a scan group, the temperature sensor and the self-diagnosis set-up equal today's literals.
- [ ] **Step 4: Convert.** TSCDR stays `raw-reg: flash calibration data`.
- [ ] **Step 5: Run.** Gate 0, host suite, Step 1 tests.
- [ ] **Step 6: Commit** `embassy-ra: adc through pac fields`.

### Task 7: ssie

**Files:** `src/ssie.rs`.

- [ ] **Step 1: Baseline.** `ssie_clocks`, `ssie_errors`, `ssie_pins`, `ssie_stream` (needs the TX→RX loopback jumper); ledger them.
- [ ] **Step 2: Gate RED.**
- [ ] **Step 3: Pin the values.** `ssicr_values`: SSICR, SSIFCR and SSISCR for 16/24/32-bit at 48 kHz and 96 kHz, as controller and as follower, equal today's literals.
- [ ] **Step 4: Convert.**
  - SSISR's error flags are write-0-to-clear.
  - The interrupt handler must keep its no-blocking shape (spec anti-goal).
- [ ] **Step 5: Run.** Gate 0, host suite, Step 1 tests.
- [ ] **Step 6: Commit** `embassy-ra: ssie through pac fields`.

### Task 8: ospi

**Files:** `src/ospi/mod.rs`, `src/ospi/flash.rs`. Memory-map reads and writes through the OSPI window aren't registers: mark them `raw-reg: memory map`.

- [ ] **Step 1: Baseline.** Every `ospi_*` test, all limited to the top 1 MB (0x93F0_0000–0x93FF_FFFF); ledger them.
- [ ] **Step 2: Gate RED.**
- [ ] **Step 3: Pin the values.** `ospi_values`: LIOCFG/CCCTL/CDCTL/CDTBUF words for 1S read-ID, 1S page program, 8D read and the calibration set-up, for both flash profiles, equal today's literals.
- [ ] **Step 4: Convert.**
  - COMSTT/INTS clears per the manual.
  - Never touch the flash's non-volatile registers or OTP (milestone 5 constraint).
- [ ] **Step 5: Run.** Gate 0, host suite, Step 1 tests.
- [ ] **Step 6: Commit** `embassy-ra: ospi through pac fields`.

### Task 9: the gate over everything, docs, full suite

**Files:** `embassy-ra/README.md` (a short "Registers" note: PAC fields everywhere; the `raw-reg:` exceptions and why), `scripts/raw-regs.sh`.

- [ ] **Step 1:** `scripts/raw-regs.sh` with no arguments. Expected: exit 0. The only `raw-reg:` lines are the out-of-scope ones in the constraints plus the buffer and memory-map sites.
- [ ] **Step 2:** The full suite:
  - the host suite;
  - `metapac-check`;
  - every board test in `tests/ra/src/bin`, `dual_*` through `run-dual.sh`;
  - the three `run-usb.sh` pairs.

  Expected: all `Test OK`. Throughput within the baselines' ranges.
- [ ] **Step 3: Commit** `embassy-ra: registers note, gate clean`.

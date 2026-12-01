# embassy-ra milestone 1: registers, clocks, GPIO, time, blinky — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Generate an RA8M2 register crate from Renesas's SVD and build the first slice of `embassy-ra`: 1 GHz clocks,
GPIO, an Embassy time driver, and a blinky on the EK-RA8M2's M85. Each piece is proven by a host test or a hardware
test run on the board.

**Architecture:**
- `ra-data` is a new repository modelled on `stm32-data`. It fetches a pinned RA_DFP pack and uses `chiptool` (as a
  library) to turn the SVD into register YAML and per-chip metadata, then generates the `renesas-ra-metapac` crate.
- `embassy-ra`, in the Embassy fork, depends on that crate by path during development.
- Hardware tests run from RAM on the M85, through `probe-rs` driving the board's J-Link, with a custom RA8M2 target
  description.

**Tech Stack:** Rust (stable, `thumbv8m.main-none-eabihf`), `chiptool` (embassy-rs, git), `embassy-executor`,
`embassy-time` (`tick-hz-62_500_000`), `embassy-hal-internal`, `cortex-m`, `cortex-m-rt`, `defmt` + `defmt-rtt`,
`probe-rs` 0.31 with a J-Link.

**Spec:** `docs/superpowers/specs/2026-12-01-embassy-ra-design.md` in this repo (branch `ra/design`). This plan is
milestone 1 of its "Milestone order".

## Global Constraints

- MIT OR Apache-2.0 on everything written here. **Never open or copy `ra-hal` / `ra-metapac` (sourcehut `~az1`,
  LGPL).** Sources are the RA8M2 User's Manual r01uh1066ej0130 rev 1.30, the RA_DFP 6.7.0 SVD/pdsc, Embassy's own HALs
  and Zephyr's EK-RA8M2 board files (Apache-2.0).
- Register source: `SVD/R7KA8M2AD.svd` inside `Renesas.RA_DFP.6.7.0.pack`, URL
  `https://www2.renesas.eu/Keil_MDK_Packs/Renesas.RA_DFP.6.7.0.pack`, sha256
  `f25f50a1534e98afda0595f46241c701c701577fca0c52d6f44cdd67642efc49`. The generated output is shipped.
- Crate names: data repo `ra-data`, generated crate `renesas-ra-metapac`, HAL `embassy-ra`. The chip feature is
  `r7ka8m2jf`.
- Version 1 runs everything **Secure**. The metapac still exposes both aliases: `pac::SYSC` at 0x4001_E000 and
  `pac::SYSC_NS` at 0x5001_E000.
- Clock bring-up order (spec, "Clock and voltage"):
  1. Unlock PRCR with 0xA503.
  2. If PLL1 is running, switch back to MOCO and stop it.
  3. Start MOSC: MOMCR 0x1A (bit 4 written 1), MOSCWTCR 0x09.
  4. Set the waits: SRAMWTSC = 1 (behind SRAMPRCR 0xA501), MRCFREQ 0x1E0000FA, MREFREQ 0xE100007D, each read back.
  5. Raise the voltage: VSCR = 1, then wait for VSCMTSF (bit 4) to clear. **The M85 caches must be off, and on chip
     version A (MCUVER at 0x02C1_EC48 reads 1) MSCR (0xE001_E000) ICACTIVE[13]/DCACTIVE[12] cleared, before this
     write.**
  6. Start PLL1: PLLCCR = (249 << 8) | 2, PLLCCR2 = 0x0551, then wait for PLLSF.
  7. Set the dividers: SCKDIVCR = 0x32233432, SCKDIVCR2 = 0x2220.
  8. Switch: SCKSCR = 5, then wait 30 µs.
  9. Lock PRCR with 0xA500, then enable the caches.
- Group A limits (MHz): CPUCLK0 1000, CPUCLK1 250, ICLK 250, MRICLK 250, MRPCLK 125, PCLKA 125, PCLKB 62.5,
  PCLKC 125, PCLKD 250, PCLKE 250, BCLK 125. PLL1 VCO 960–2400, PLL input after PLIDIV 8–24, PLL1P ≤ 1000. CPUCLK0
  above 600 needs VSCR_1. A 3/6/12/24 division may not be mixed with 2/4/8/16/32/64 divisions.
- No allocation, no locks and no blocking in interrupt handlers. Use `embassy-hal-internal` conventions
  (`Peri<'d, T>`, `peripherals!`).
- EK-RA8M2 facts: crystal 24 MHz; LED1 P600 (active high); switch S1 P009 (active low, needs the pull-up). J-Link
  devices `R7KA8M2JF_CPU0` (AP 0) and `R7KA8M2JF_CPU1` (AP 2).
- Commit messages short and lowercase. Never push. Branch `ra/m1` in the Embassy fork, from `ra/design`; `main` in the
  new local repo `~/GitHub/ra-data`.

## Review Focus

1. **`init` after another program has started PLL1** (a debugger reset after the board's demo ran): `init` must drop to
   MOCO and stop PLL1 before writing PLLCCR, not hang. Pinned in Task 4 (`clocks_from_running_pll`).
2. **`init` with the caches already on** (chip version A erratum): the caches, and MSCR's ICACTIVE/DCACTIVE, are
   turned off around the voltage change and back on after. Pinned in Task 4 (`clocks_with_caches_on`).
3. **An alarm that falls across the 32-bit counter wrap** (every 68.7 s at 62.5 MHz): it still fires on time. Pinned in
   Task 6 (`alarm_across_wrap`).
4. **The PFS write-protect left open** after a pin is configured: PWPR must be relocked. Pinned in Task 5
   (`pfs_relocked`).
5. **An impossible clock `Config`** (VCO out of range, a mixed 3/2 division, CPUCLK0 above 600 MHz on VSCR_2) is
   rejected with an error before any register is touched. Pinned in Task 4's host tests.

---

## File Structure

| File | Responsibility |
|---|---|
| `~/GitHub/ra-data/fetch-pack.sh` | download the pinned pack, verify sha256, extract `SVD/R7KA8M2AD.svd` and the `.pdsc` to `sources/` |
| `~/GitHub/ra-data/ra-data-gen/src/main.rs` | CLI: `extract` (SVD → `data/registers/*.yaml`) and `generate` (data → `build/renesas-ra-metapac`) |
| `~/GitHub/ra-data/ra-data-gen/src/extract.rs` | SVD → chiptool IR per block, applies `data/transforms/*.yaml`, writes one YAML per block version |
| `~/GitHub/ra-data/ra-data-gen/src/chips.rs` | per-chip metadata: memories, cores, peripheral instances (S and NS), pins |
| `~/GitHub/ra-data/ra-data-gen/src/generate.rs` | writes the metapac crate: `pac` (chiptool generate) plus `metadata` |
| `~/GitHub/ra-data/data/chips/R7KA8M2JF.yaml` | hand-checked chip data that isn't in the SVD (cores, TCMs, MRAM, group A limits) |
| `~/GitHub/ra-data/ra-data-gen/tests/sysc.rs` | host tests on the extracted IR |
| `~/GitHub/ra-data/metapac-check/` | host crate that depends on the generated metapac and checks addresses |
| `tests/ra/R7KA8M2JF.yaml` | probe-rs target description (M85 + M33, SRAM, no flash algorithm) |
| `tests/ra/` (`Cargo.toml`, `.cargo/config.toml`, `build.rs`, `memory.x`, `src/bin/*.rs`) | hardware tests, run from SRAM |
| `embassy-ra/Cargo.toml`, `build.rs`, `src/lib.rs` | the HAL crate, chip feature, `peripherals!` from metadata, `init` |
| `embassy-ra/src/rcc/{mod.rs,plan.rs,ra8m2.rs}` | clock `Config`, the pure `plan()` (host-tested), and the register sequence |
| `embassy-ra/src/gpio.rs` | `Output`, `Input`, `Flex` over PORT + PFS |
| `embassy-ra/src/interrupt.rs` | ICU event → NVIC slot binding (IELSR) |
| `embassy-ra/src/time_driver.rs` | GPT320 time driver |
| `examples/ra8m2/` | blinky |

---

### Task 1: probe-rs target and a RAM test runner

**Files:**
- Create: `tests/ra/R7KA8M2JF.yaml`, `tests/ra/Cargo.toml`, `tests/ra/.cargo/config.toml`, `tests/ra/memory.x`,
  `tests/ra/build.rs`, `tests/ra/src/bin/hello.rs`

**Interfaces:**
- Produces:
  - A runner, `probe-rs run --chip-description-path R7KA8M2JF.yaml --chip R7KA8M2JF --probe <J-Link> --elf`, set in
    `.cargo/config.toml`, that loads an ELF into SRAM and streams defmt.
  - `tests/ra` crate conventions: one binary per test in `src/bin/`; a test passes when it logs `Test OK` and calls
    `cortex_m::asm::bkpt()` (Embassy's `tests/` convention).

- [ ] **Step 1: Write the target description**

`R7KA8M2JF.yaml`, in probe-rs's chip-description format:
- **Family:** `RA8M2`.
- **Variant:** `R7KA8M2JF`.
- **Cores:** `cm85` (type `armv8m`, `ap: 0`) and `cm33` (type `armv8m`, `ap: 2`).
- **Memory:** RAM `0x2200_0000..0x221A_0000` for both cores; NVM `0x0200_0000..0x0210_0000` marked non-boot, with no
  flash algorithm.

- [ ] **Step 2: Write `hello.rs`**

It's `#![no_std] #![no_main]` with `cortex-m-rt`, `defmt-rtt` and `panic-probe`:
- logs `defmt::info!("hello from the M85")`;
- reads `0xE000_ED00` (CPUID);
- asserts the part number field `(cpuid >> 4) & 0xFFF == 0xD23` (Cortex-M85);
- logs `Test OK` and breakpoints.

`memory.x` puts FLASH (code) at `0x2200_0400`, 511K, and RAM at `0x2208_0000`, 1024K. Link with Embassy's
`tests/link_ram_cortex_m.x`, which `build.rs` copies to `OUT_DIR`, as `tests/mcxa2xx` does.

- [ ] **Step 3: Run it on the board**

Run: `cd tests/ra && cargo run --release --bin hello`
Expected: `hello from the M85` then `Test OK`, exit 0. If probe-rs can't attach to the M85 through the J-Link, rule on
it and switch the runner to `JLinkGDBServerCLExe -device R7KA8M2JF_CPU0` + `arm-none-eabi-gdb` with RTT. Record which
runner is used in `tests/ra/README.md`.

- [ ] **Step 4: Commit**

```bash
git add tests/ra
git commit -m "tests/ra: probe-rs target for the ra8m2 and a ram test runner"
```

---

### Task 2: `ra-data`: fetch the pack and extract register YAML

**Files:**
- Create: `~/GitHub/ra-data/` (git init, `LICENSE-MIT`, `LICENSE-APACHE`, `README.md`, `.gitignore` with `sources/`
  and `build/`), `fetch-pack.sh`, `ra-data-gen/Cargo.toml`, `ra-data-gen/src/{main.rs,extract.rs}`,
  `data/transforms/ra8m2.yaml`, `ra-data-gen/tests/sysc.rs`

**Interfaces:**
- Produces:
  - `fetch-pack.sh`: exits non-zero on a sha256 mismatch and writes `sources/R7KA8M2AD.svd` and
    `sources/Renesas.RA_DFP.pdsc`.
  - `ra-data-gen extract`: writes `data/registers/<block>_<version>.yaml` (chiptool IR) for the blocks listed below.
  - `fn extract(svd: &Path, transforms: &[Path]) -> Result<BTreeMap<String, chiptool::ir::IR>>`, keyed by
    `<block>_<version>`.

Version 1 blocks, with their SVD peripheral names: `SYSC`, `SRAM`, `MRAM`, `CPU_CTRL`, `MSTP`, `ICU`, `ICU_COMMON`,
`IPC`, `CACHE`, `PFS`, `PORT0` and `PORT1` (the SVD has two PORT register layouts: PORT0, 5–9 derive from PORT0 and
PORT2–4 from PORT1; check whether PORTA–D match one of them), `GPT320` (as `gpt32`), `AGT0`. The block version
suffix is `v1` for all of them, except two PORT layouts, which become `port_v1` / `port_v2` after you compare them.

- [ ] **Step 1: Write the failing tests**

`ra-data-gen/tests/sysc.rs` reads `sources/R7KA8M2AD.svd`. The tests fail with a clear message if
`fetch-pack.sh` hasn't run.

```rust
#[test] fn pllccr_is_32_bit_at_0xac_with_9_bit_pllmul()   // block sysc_v1: register PLLCCR offset 0xAC, size 32; field PLLMUL bit_offset 8, bit_size 9; PLIDIV 0/2; PLSRCSEL 4/1
#[test] fn sckdivcr2_has_cpuck0_cpuck1_mrick()             // SCKDIVCR2 offset 0x24 size 16; CPUCK0 0/4, CPUCK1 4/4, MRICK 12/4
#[test] fn vscr_at_0x14_with_vscmtsf_bit_4()
#[test] fn cpu_ctrl_actcsr_is_an_array_of_two_at_0x60()    // array len 2, stride 4; ACT field bit 7
#[test] fn sram_wtsc_and_mram_freq_registers()             // SRAM SRAMWTSC 0x08; MRAM MRCFREQ 0x04, MREFREQ 0x08
#[test] fn derived_peripherals_share_a_block()             // GPT321..3213 map to gpt32_v1; AGT1 to agt_v1
```

- [ ] **Step 2: Run them to see them fail**

Run: `./fetch-pack.sh && cargo test -p ra-data-gen`
Expected: compile error, `extract` not defined.

- [ ] **Step 3: Implement `fetch-pack.sh` and `extract`**

- Parse with `chiptool`'s SVD loader and `svd2ir`.
- Run each block through the transforms in `data/transforms/ra8m2.yaml`. Use chiptool's transform ops to merge
  derived peripherals, name the register arrays (`CPU%sACTCSR` → `ACTCSR[2]`) and strip `_NS` duplicates (NS
  instances become metadata aliases, not blocks).
- Write the YAML sorted, so regeneration diffs cleanly.

- [ ] **Step 4: Run the tests to see them pass**

Run: `cargo test -p ra-data-gen`
Expected: 6 passed. Run `ra-data-gen extract` twice; `git status` shows no change the second time.

- [ ] **Step 5: Commit**

```bash
git -C ~/GitHub/ra-data add -A
git -C ~/GitHub/ra-data commit -m "ra-data: fetch the ra_dfp pack, extract ra8m2 register yaml"
```

---

### Task 3: chip metadata and the generated `renesas-ra-metapac`

**Files:**
- Create: `data/chips/R7KA8M2JF.yaml`, `ra-data-gen/src/{chips.rs,generate.rs}`, `metapac-check/{Cargo.toml,src/lib.rs}`

**Interfaces:**
- Consumes: Task 2's `extract`.
- Produces: `build/renesas-ra-metapac`, a crate with these features:
  - `r7ka8m2jf`;
  - `rt` (vector table: 96 device interrupts named `IEL0`..`IEL95`, since RA routes events through ICU IELSR slots);
  - `metadata`.
- With those features enabled, it exports:
  - `pac::<INSTANCE>` and `pac::<INSTANCE>_NS` for every SVD peripheral;
  - `pac::<block>::{regs, vals}` modules;
  - `metadata::METADATA: Metadata { name, cores: &[Core { name, primary }], memory: &[MemoryRegion { name, kind, address, size, core: Option<&str> }], peripherals: &[Peripheral { name, address, ns_address, block }], pins: &[Pin { name, port, pin }] }`.

`data/chips/R7KA8M2JF.yaml` holds the facts the SVD doesn't:
- **cores:** `cm85` (primary), `cm33`;
- **memory:** MRAM `0x0200_0000` 1M; SRAM `0x2200_0000` 0x1A_0000; cm85 ITCM `0x0` 128K and DTCM `0x2000_0000` 128K;
  cm33 CTCM 64K and STCM 64K (each core's own view, from the pdsc `Pname` entries);
- **pins:** from the PFS register names `PnnnPFS` in the SVD.

- [ ] **Step 1: Write the failing check crate**

`metapac-check/src/lib.rs`, host tests with `features = ["r7ka8m2jf", "metadata"]`:

```rust
#[test] fn secure_and_ns_aliases()   // pac::SYSC.pllccr().as_ptr() as usize == 0x4001_E0AC; pac::SYSC_NS.pllccr().as_ptr() as usize == 0x5001_E0AC
#[test] fn cpu1_actcsr()             // pac::CPU_CTRL.actcsr(1).as_ptr() as usize == 0x4000_F064
#[test] fn gpt320_and_port6()        // pac::GPT320.as_ptr() as usize == 0x4032_2000; pac::PORT6.as_ptr() == 0x4040_00C0
#[test] fn metadata_memory()         // METADATA.memory has SRAM 0x2200_0000/0x1A_0000 and a cm85 DTCM 0x2000_0000/0x2_0000
#[test] fn metadata_pins()           // METADATA.pins contains P600 (port 6, pin 0) and P009 (port 0, pin 9)
```

- [ ] **Step 2: Run it to see it fail**

Run: `cargo test --manifest-path metapac-check/Cargo.toml`
Expected: failure, `renesas-ra-metapac` not found at `../build/renesas-ra-metapac`.

- [ ] **Step 3: Implement `chips.rs`, `generate.rs` and `ra-data-gen generate`**

Use chiptool's `generate` for `pac`, configured as `stm32-data` configures it (common `Reg`/`RW` types, no
`svd2rust` API). Emit `metadata` as Rust statics.

- [ ] **Step 4: Run it to see it pass**

Run: `cargo run -p ra-data-gen -- generate && cargo test --manifest-path metapac-check/Cargo.toml`
Expected: 5 passed. Also `cargo build --target thumbv8m.main-none-eabihf --features r7ka8m2jf,rt` inside
`build/renesas-ra-metapac` succeeds.

- [ ] **Step 5: Commit**

```bash
git -C ~/GitHub/ra-data add -A
git -C ~/GitHub/ra-data commit -m "ra-data: chip metadata and the generated renesas-ra-metapac"
```

(`build/` is ignored. The generated crate is produced by `generate`, not committed. Publishing it is a later step.)

---

### Task 4: `embassy-ra` skeleton and clocks

**Files:**
- Create: `embassy-ra/{Cargo.toml,build.rs,src/lib.rs,src/rcc/mod.rs,src/rcc/plan.rs,src/rcc/ra8m2.rs}`,
  `tests/ra/src/bin/{clocks.rs,clocks_from_running_pll.rs,clocks_with_caches_on.rs}`
- Modify: `tests/ra/Cargo.toml` (depend on `embassy-ra`)

**Interfaces:**
- Consumes: `renesas-ra-metapac` (path `../../ra-data/build/renesas-ra-metapac`), features `r7ka8m2jf`, `rt`,
  `metadata`.
- Produces:
  - `embassy_ra::init(config: embassy_ra::Config) -> embassy_ra::Peripherals`. It panics if called twice. In milestone
    2 it becomes `init_primary`.
  - `Config { rcc: rcc::Config }`.
  - `rcc::Config`:
    - `mosc: Option<Hertz>`;
    - `pll1: Option<Pll { div: PllDiv, mul: u16, frac: PllFrac, p: PllOutDiv, q: PllOutDiv, r: PllOutDiv }>`;
    - `sys: SysClkSrc` (`Moco | Mosc | Pll1P`);
    - `div: Dividers { cpu0, cpu1, iclk, mriclk, mrpclk, pclka, pclkb, pclkc, pclkd, pclke, bclk: ClkDiv }`;
    - `voltage: VoltageScale` (`Vscr1 | Vscr2`).
  - `rcc::Config::default()` is the reset state (MOCO 8 MHz, VSCR_2).
  - `rcc::Config::pll_1ghz(mosc: Hertz)` returns the plan in the Global Constraints, from a 24 MHz crystal.
  - `rcc::plan(&rcc::Config) -> Result<Clocks, ConfigError>` is pure, with no register access.
  - `Clocks { cpu0, cpu1, iclk, mriclk, mrpclk, pclka, pclkb, pclkc, pclkd, pclke, bclk: Hertz }`.
  - `rcc::clocks() -> &'static Clocks` after `init`.
  - `ConfigError` covers: `VcoOutOfRange`, `PllInputOutOfRange`, `ClockTooFast { clock: &'static str, hz: u32 }`,
    `NeedsVscr1`, `MixedDivisions`, `NoSource`.

- [ ] **Step 1: Write the failing host tests for `plan`**

In `embassy-ra/src/rcc/plan.rs`, `#[cfg(test)]`, run on the host (`cargo test -p embassy-ra --features r7ka8m2jf
--target x86_64-unknown-linux-gnu --lib`; gate the non-host modules with `#[cfg(not(test))]` where needed):

```rust
#[test] fn pll_1ghz_from_24mhz()        // cpu0 1_000_000_000, cpu1 250 MHz, iclk 250, mriclk 250, mrpclk 125, pclka 125, pclkb 62.5, pclkc 125, pclkd 250, pclke 250, bclk 125 (MHz)
#[test] fn reset_config_is_moco_8mhz()  // every clock 8 MHz
#[test] fn rejects_vco_out_of_range()   // mul 100 from 24 MHz / 3 → 800 MHz VCO → Err(VcoOutOfRange)
#[test] fn rejects_cpu0_over_600_on_vscr2()   // pll_1ghz with voltage Vscr2 → Err(NeedsVscr1)
#[test] fn rejects_mixed_divisions()    // iclk Div3 with pclka Div4 → Err(MixedDivisions)
#[test] fn rejects_iclk_over_250()      // iclk Div2 at 1 GHz → Err(ClockTooFast { clock: "iclk", .. })
```

- [ ] **Step 2: Run them to see them fail**

Expected: compile error, `plan` not defined.

- [ ] **Step 3: Implement the crate skeleton and `plan`**

- `build.rs` reads `METADATA` (as `embassy-stm32/build.rs` does) and generates `peripherals!` with one singleton per
  peripheral instance and per pin (`P600`, `P009`, …).
- `plan` encodes the group A limits from the Global Constraints.

- [ ] **Step 4: Run the host tests**

Expected: 6 passed.

- [ ] **Step 5: Write the failing hardware tests**

- **`clocks.rs`:**
  - `init(Config { rcc: rcc::Config::pll_1ghz(Hertz(24_000_000)) })`;
  - read back SCKSCR == 5, SCKDIVCR == 0x3223_3432, SCKDIVCR2 == 0x2220, VSCR == 1;
  - measure CPUCLK0 against SysTick on its reference clock (MOCO/8 = 1 MHz) over 100 000 ticks, with DWT CYCCNT;
  - assert 940–1060 MHz (MOCO tolerance; the bench measured 961);
  - assert `rcc::clocks().cpu0 == 1 GHz`.
- **`clocks_from_running_pll.rs`:** before `init`, use `pac` to start MOSC and PLL1 at a different setting
  (PLLCCR = (199 << 8) | 2, i.e. 1.6 GHz VCO), and switch SCKSCR to 5 with CPUCK0 /2. Then `init(pll_1ghz)`. Same
  assertions as `clocks.rs`.
- **`clocks_with_caches_on.rs`:** enable CCR.IC/DC before `init(pll_1ghz)`. Same assertions, and CCR.IC/DC set again
  afterwards.

- [ ] **Step 6: Run them to see them fail**

Run: `cd tests/ra && cargo run --release --bin clocks`
Expected: compile error, `init` doesn't apply the config yet.

- [ ] **Step 7: Implement `rcc::ra8m2::apply(&Config, &Clocks)`**

It follows the bring-up order in the Global Constraints exactly. Turn off the caches (and MSCR on version A) for steps
5–8, and enable them in step 9. Use `pac` registers, with no raw addresses except MSCR and MCUVER, each with a comment
citing its source.

- [ ] **Step 8: Run all three hardware tests**

Expected: each logs the measured MHz and `Test OK`.

- [ ] **Step 9: Commit**

```bash
git add embassy-ra tests/ra
git commit -m "embassy-ra: crate skeleton, ra8m2 clocks to 1 ghz"
```

---

### Task 5: GPIO

**Files:**
- Create: `embassy-ra/src/gpio.rs`, `tests/ra/src/bin/{gpio.rs,pfs_relocked.rs}`

**Interfaces:**
- Consumes: `Peripherals` pin singletons; `pac::PFS`, `pac::PORTn`.
- Produces (Embassy-standard API):
  - `Level`, `Pull { None, Up }` (RA has no pull-down), `Drive { Low, Middle, High, HighSpeedHigh }`;
  - `Output::new(pin, Level, Drive)` with `set_high`, `set_low`, `toggle`, `is_set_high`;
  - `Input::new(pin, Pull)` with `is_high`, `is_low`;
  - `Flex`;
  - `pub(crate) fn set_peripheral_function(pin, psel: u8)` for later drivers;
  - `embedded-hal` 1.0 `OutputPin` / `InputPin` impls.

- [ ] **Step 1: Write the failing hardware tests**

- **`gpio.rs`:**
  - `Output::new(p.P600, Level::Low, Drive::Low)`;
  - `set_high`, then assert `PORT6` PIDR bit 0 reads 1; `set_low`, then assert 0;
  - `Input::new(p.P009, Pull::Up)`, assert `is_high()` (S1 not pressed).
- **`pfs_relocked.rs`:** after `Output::new`, assert the PWPR register (in `PFS` or `PMISC`, per the SVD) has B0WI = 1
  and PFSWE = 0.

- [ ] **Step 2: Run them to see them fail**

Expected: compile error, `gpio` not found.

- [ ] **Step 3: Implement `gpio.rs`**

Every PFS write is: unlock PWPR (B0WI = 0, then PFSWE = 1), write `PmnPFS`, relock (PFSWE = 0, then B0WI = 1), inside
a critical section. Output and input go through `PORTn` PODR/PDR/PIDR (or PCNTR1–3, per the SVD), not PFS.

- [ ] **Step 4: Run them to see them pass**

Expected: `Test OK` for both.

- [ ] **Step 5: Commit**

```bash
git add embassy-ra tests/ra
git commit -m "embassy-ra: gpio over port and pfs"
```

---

### Task 6: interrupts and the GPT time driver

**Files:**
- Create: `embassy-ra/src/{interrupt.rs,time_driver.rs}`, `tests/ra/src/bin/{timer.rs,alarm_across_wrap.rs}`

**Interfaces:**
- Consumes: `pac::ICU` (IELSRn), `pac::GPT320`, `pac::MSTP`, `rcc::clocks()`.
- Produces:
  - `interrupt::bind(slot: Iel, event: Event)`, where `Event` is the ICU event number from the manual's event table and
    `Iel` is one of the 96 NVIC slots. Version 1 allocates statically: the time driver takes `IEL0`, and the slot-claim
    API arrives with the runtime claim in milestone 2.
  - The time driver: feature `time-driver-gpt320`, `embassy-time` with `tick-hz-62_500_000`.
- Time driver specifics:
  - GPT320 runs up-counting on PCLKD / 4 = 62.5 MHz (GTCR.TPCS). The prescaler code is in the manual's GPT chapter;
    confirm that /4 exists.
  - Overflow plus GTCCRA compare drive the period counter and the alarm, in the usual Embassy two-half-period scheme
    (as in `embassy-stm32`'s time driver).
  - If `rcc::clocks().pclkd != 250 MHz`, `init` panics with a message naming the timer.

- [ ] **Step 1: Write the failing hardware tests**

- **`timer.rs`:**
  - `#[embassy_executor::main]`;
  - measure `Timer::after_millis(100).await` with DWT CYCCNT at 1 GHz;
  - assert 99.5–100.5 ms;
  - assert `Instant::now()` is monotonic over 1000 reads.
- **`alarm_across_wrap.rs`:**
  - after `init`, use `pac` to write GPT320 GTCNT = 0xFFFF_FFFF − 62_500 (1 ms before the wrap);
  - `Timer::after_millis(5).await`;
  - assert the elapsed DWT time is 4.9–5.1 ms;
  - assert `Instant::now()` afterwards is greater than before the wrap.

The test's setup helper re-syncs the driver's period counter to match. Expose it as
`#[doc(hidden)] pub fn __test_set_counter(v: u32)` behind feature `_test`.

- [ ] **Step 2: Run them to see them fail**

Expected: compile error, `time_driver` not found.

- [ ] **Step 3: Implement `interrupt.rs` and `time_driver.rs`**

Find the event numbers for GPT320's overflow and compare-A in the RA8M2 manual's ICU event table, and cite the table in
a comment.

- [ ] **Step 4: Run them to see them pass**

Expected: `Test OK` for both, with the measured times logged.

- [ ] **Step 5: Commit**

```bash
git add embassy-ra tests/ra
git commit -m "embassy-ra: icu interrupt binding and a gpt320 time driver"
```

---

### Task 7: blinky example and the README

**Files:**
- Create: `examples/ra8m2/{Cargo.toml,.cargo/config.toml,build.rs,memory.x,src/bin/blinky.rs}`, `embassy-ra/README.md`

**Interfaces:**
- Consumes: `init`, `rcc::Config::pll_1ghz`, `gpio::Output`, `embassy_time::Timer`.

- [ ] **Step 1: Write `blinky.rs`**

Toggle LED1 (P600) every 250 ms, logging the count with defmt. It runs from SRAM, with the same `memory.x` as
`tests/ra`.

- [ ] **Step 2: Build and run it on the board**

Run: `cd examples/ra8m2 && cargo run --release --bin blinky`
Expected: defmt prints a rising count about every 250 ms, and LED1 visibly blinks. You can't see the LED, so check the
log cadence and read PODR bit 0 of PORT6 alternating through two log lines.

- [ ] **Step 3: Write `embassy-ra/README.md`**

Cover:
- what's supported (RA8M2, M85, clocks, GPIO, time);
- how to regenerate the metapac (`ra-data`: `./fetch-pack.sh && cargo run -p ra-data-gen -- extract && cargo run -p
  ra-data-gen -- generate`);
- how to run the tests on an EK-RA8M2;
- the licence (MIT OR Apache-2.0), and a note that the register data comes from Renesas's SVD.

- [ ] **Step 4: Run every hardware test once more**

Run: `cd tests/ra && for t in hello clocks clocks_from_running_pll clocks_with_caches_on gpio pfs_relocked timer alarm_across_wrap; do cargo run --release --bin $t || exit 1; done`
Expected: 8 × `Test OK`.

- [ ] **Step 5: Commit**

```bash
git add examples/ra8m2 embassy-ra/README.md
git commit -m "examples/ra8m2: blinky; embassy-ra readme"
```

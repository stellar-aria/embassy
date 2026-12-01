# embassy-ra milestone 3c: ADC — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** An Embassy driver for the RA8M2's 16-bit A/D converter (ADC16H) in SAR mode: calibrated 12-bit single
conversions and multi-channel scans, blocking and async. Analog pins come from the generated pin-function table, and
the internal channels are covered: self-diagnosis, internal reference and temperature sensor. All of it is proven on
the EK-RA8M2 without wiring.

**Architecture:**
- **Pin table:** `ra-data`'s pin-function table gains the manual's ASEL rows (analog functions). They are stored as
  PSEL 0 entries (`[0, AN000]`), the setting the manual requires for analog use. `embassy-ra`'s build script turns
  them into `adc::AdcPin` impls.
- **Driver:** `adc::Adc<'d, M: Mode>` owns the `ADC_B` block, which holds both converter units. Its constructor
  computes ADCLK, the successive-approximation time and the sampling-state tables from `rcc::clocks().pclka`. It then
  runs the self-calibration on unit 0 and then unit 1 (Table 53.17).
- **Conversion:** a read puts its channels on virtual channels 0.., assigns them to scan group 0, points scan group 0
  at the unit that can convert them, starts it by software (ADSTR0), and waits for scan end. Blocking reads poll
  ADSCANENDSR; async reads wait for scan group 0's interrupt `ADC_ADI0`.

**Tech Stack:** as milestones 3a and 3b (no new dependencies).

**Spec:** `docs/superpowers/specs/2026-12-01-embassy-ra-design.md`: v1 scope "Panel: IIC (I²C), SPI, ADC", "Driver
APIs … follow Embassy conventions … async and blocking variants". Third of the four milestone 3 plans. Builds on branch
`ra/m3-spi`.

## Global Constraints

- Everything from milestones 1–3b holds:
  - MIT OR Apache-2.0; never open `ra-hal` / `ra-metapac`; Secure only;
  - commit messages short and lowercase; never push;
  - cite manual sections;
  - no allocation, locks or blocking in interrupt handlers;
  - a final review whose findings are all fixed, Minors included (Kate, 2026-12-01).
- Branch `ra/m3-adc` from `ra/m3-spi`; `ra-data` on its `main`.
- Manual: `~/Skyline/ra8m2_som/docs/reference/mcu/ra8m2-group-users-manual-hardware/`:
  - ch59 ADC16H (section 53), ch61 TSN (section 55), ch26 I/O ports (section 20);
  - ch68 electrical characteristics (Tables 62.91, 62.104, 62.107), ch17 MSTP, ch20 ICU.
- **Instances (SVD):**
  - `ADC_B` at 0x4033_8000 holds both units (ADC0, ADC1).
  - `TSN` at 0x4023_5000 (TSCR at +0x00: TSOE bit 4, TSEN bit 7).
  - TSN calibration data is not in the SVD: TSCDR at 0x02C1_EDA0 and TSCDR2 at 0x02C1_EDA4, each with 12 bits of data
    in bits 11:0 (55.2.2, 55.2.3).
- **Module stop:** MSTPCRD.MSTPD21 (ADC16H), MSTPD22 (TSN) (11.2).
- **Clock (53.2.1.1–3, 53.8.1 step 4):**
  - ADCLKCR: CLKSEL 1:0 = 0b10 (PCLKA), DIVR 18:16 = divisor − 1 (1–5).
  - ADCLKENR.CKEN = 1, then wait for ADCLKSR.CLKSR = 1.
  - ADCLK must be 25–60 MHz (typ 50) and ≤ PCLKA (Table 62.91). Under `pll_1ghz`, PCLKA is 125 MHz, so /3 gives
    41.67 MHz.
- **Mode:** ADMDR.ADMD0 3:0 = ADMD1 11:8 = 0x0 (SAR, single scan). ADSYCR keeps its reset value (synchronous
  operation off).
- **Timing (Table 62.91, AVCC 2.7–3.63 V):**
  - Successive approximation time 100–200 ns (ADCNVSTR: CST0 5:0, CST1 13:8, 3–63 states).
  - Minimum sampling times:
    - high-speed channels (AN000–AN011) and self-diagnosis: 1 tADcyc + 40 ns, and at least 1 tADcyc + 1.6 tCmp when
      tCmp > 100 ns (note 1);
    - middle-speed (AN012–AN015): 180 ns;
    - low-speed (AN016–AN022): 400 ns;
    - temperature sensor and internal reference: 4.15 µs (Tables 62.104, 62.107).
  - ADSSTRn.SST 9:0 = 2–1023 states.
  - Self-calibration: ADCALSTCR (offset 0x264) CALADSST 9:0 (sampling, same rule as high-speed) and CALADCST 21:16 (=
    CST).
  - A/D start-up time 2 µs before calibration (53.8.1 step 6).
- **Self-calibration (53.3.8.2, Table 53.17):**
  - Required after reset or module-stop release, ADCLK changes, or mode changes (Table 53.16).
  - Order: ADC0, then ADC1, one at a time.
  - ADCALSTR (offset from the SVD, 53.2.10.1): ADCALST0 2:0, ADCALST1 10:8; b0 internal circuit, then b1
    gain/offset.
  - Done when ADCALENDSR (0xC98) CALENDF0/1 = 1; clear via ADCALENDSCR (0xC9C). ADERSR (0xC88) ADERF0/1 report errors.
- **Channels (CNVCS, 53.2.3.1):**
  - AN000–AN022 = 0x00–0x16; self-diagnosis unit 0 = 0x60 and unit 1 = 0x61; temperature 0x64; internal reference
    0x65.
  - Unit per channel (Table 53.4):
    - unit 0 only: AN000–AN005, AN012, AN014, self-diagnosis 0x60;
    - unit 1 only: AN006–AN011, AN013, AN015, self-diagnosis 0x61;
    - either unit: AN016–AN022, temperature, internal reference.
- **Virtual channel n (53.2.3):**
  - ADCHCRn: SGSEL 4:0 = scan group + 1, CNVCS 14:8, AINMD 15 (1 = differential: self-diagnosis only), SSTSEL 19:16.
  - ADDOPCRAn = 0 (no digital filter in SAR mode).
  - ADDOPCRCn: ADPRC 17:16 (0b10 = 12-bit, 0b00 = 16-bit), SIGNSEL 20 (1 = unsigned; 0 for self-diagnosis).
- **Scan group 0:** ADSGER.SGRE0; ADSGCR0.SGADS0 1:0 (0 = ADC0, 1 = ADC1); ADSGDCR0.DIAGVAL 2:0 (0b100/0b101/0b110 =
  self-diagnosis modes 1/2/3, else 0).
- **Start and end:**
  - ADSTR0 (0xC20) starts scan group 0.
  - ADSCANENDSR.SCENDF0 is set at scan end; clear it with ADSCANENDSCR (0xD54).
  - ADINTCR.ADIE0 raises event `ADC_ADI0` = 0x34D (Table 14.5).
  - ADSTOPR (ADSTOP0 bit 0, ADSTOP1 bit 8) force-stops a unit.
  - ADSR: ADACT0/1 bits 0/1, CALACT0/1 bits 16/17.
- **Data (53.2.13):**
  - ADDRn (0x2000 + 4n) holds analog input channel n's result; ADEXDRk (0x2180 + 4k, k = CNVCS − 0x60) holds the
    internal channels'.
  - DATA is bits 15:0; ERR (bit 31) = 1 means the result is not guaranteed.
- **Internal reference:** ADREFCR (0x320) VDE bit 0 = 1 to convert it (53.3.12); 0.77–0.84 V (Table 62.104).
- **Self-diagnosis expected values (Tables 53.19, 53.20, 16-bit signed):** mode 1 0x0000, mode 2 0x8000, mode 3
  0x7FFF.
- **Temperature (55.3.1):**
  - TSCDR holds CAL105 (Tj max 95 or 105 °C parts, such as the EK's R7KA8M2JF**L**CAC) or CAL125 (Tj max 125 °C).
    TSCDR2 holds CAL-40. Both were measured at AVCC0 = VREFH0 = 3.3 V.
  - T = −40 + (code − CAL−40) × (T_high + 40) / (CAL_high − CAL−40), with code the 12-bit reading.
  - After TSCR.TSEN = 1, wait tTSTBL = 30 µs; then set TSOE (Table 55.2).
- **Analog pins (20.6, Table 53.57 step 2):** with PMR = 0, PDR = 0 and PSEL = 0, set ASEL (bit 15) = 1.

## Review Focus

1. **Channels from two units in one scan** (AN000 on unit 0 with AN006 on unit 1): `read_many` returns
   `Err(Error::UnitMismatch)` and doesn't start a scan. It must not convert one of them on the wrong unit, which gives
   undefined results (53.3.6). Pinned in Task 4 (`adc_async`, and the host test `unit_for_scan`).
2. **An async read dropped after the scan started:** scan group 0 is stopped (ADSTOPR), the scan-end flag and
   interrupt are cleared, and the next read returns a correct value. Pinned in Task 4 (`adc_async`, using
   `poll_once` then drop).
3. **A slower PCLKA** (a clock config other than `pll_1ghz`): ADCLK, CST and the sampling states follow
   `rcc::clocks().pclka`. A PCLKA that can't give 25–60 MHz panics with the value. Pinned in Task 2 (host tests
   `adclk_for` and `timing_at_31mhz`).
4. **A conversion flagged ERR** (bit 31): the read returns `Err(Error::Conversion)`, never a silently wrong number.
   Pinned in Task 3 (host test `data_word`).
5. **More than 8 channels in one scan** (SAR mode's limit, 53.3.6), or none: `read_many` returns
   `Err(Error::TooManyChannels)` (or `Ok` with nothing done for an empty list). It must not silently drop the 9th
   channel. Pinned in Task 4 (`adc_async`).

---

## File Structure

| File | Responsibility |
|---|---|
| `~/GitHub/ra-data/ra-data-gen/src/pinfunctions.rs`, `data/chips/R7KA8M2JF-pinfunctions.yaml`, `ra-data-gen/tests/pinfunctions.rs` | ASEL rows as PSEL 0 entries |
| `~/GitHub/ra-data/ra-data-gen/src/extract.rs`, `metapac-check/src/lib.rs` | `adc_v1` (ADC_B) and `tsn_v1` blocks |
| `embassy-ra/build.rs` | `AdcPin` impls from PSEL 0 `ANnnn` entries |
| `embassy-ra/src/adc.rs` | `Adc`, `Config`, channels, timing maths, calibration, blocking/async reads, temperature |
| `tests/ra/src/bin/{adc_diag,adc_vref,adc_temp,adc_pin,adc_async}.rs` | hardware tests |

---

### Task 1: analog pin functions and the ADC/TSN blocks in ra-data

**Files:**
- Modify: `~/GitHub/ra-data/ra-data-gen/src/{pinfunctions.rs,extract.rs}`, `ra-data-gen/tests/pinfunctions.rs`,
  `metapac-check/src/lib.rs`, `data/chips/R7KA8M2JF-pinfunctions.yaml` (regenerated)

**Interfaces:**
- Produces:
  - In each port table, the row whose first cell is `ASEL bit` gives each pin's analog functions. They are stored as
    `Function { psel: 0, signal }`, one per `/`-separated name, with `<br>` removed (`AN000/IVCMP<br>2` → `AN000`,
    `IVCMP2`).
  - The pin-function YAML and `METADATA.pin_functions` carry these as `psel: 0`.
  - Blocks `adc_v1` (from `ADC_B`) and `tsn_v1` (from `TSN`), giving the pac instances `ADC_B` and `TSN`.

- [ ] **Step 1: Write the failing tests**

```rust
// ra-data-gen/tests/pinfunctions.rs
#[test] fn analog_channels_once_each()  // every ANnnn (n = 000..=022) appears as a psel-0 entry on exactly one pin
#[test] fn known_analog()               // P000 has (0, "AN000") and (0, "IVCMP2"); P014 has (0, "AN014") and (0, "DA0") (Table 20.8's ASEL row)
// parse_cell_forms gains an ASEL row: "|ASEL bit||AN000/<br>IVCMP<br>2|—|" → P700 (0,"AN000"), (0,"IVCMP2"); P701 nothing
// the existing `known_entries` assertion `all psel != 0` becomes: psel 0 only for ASEL entries (signals starting AN, IVCMP, IVREF, DA)
// metapac-check
#[test] fn adc_and_tsn_blocks()         // pac::ADC_B.as_ptr() == 0x4033_8000; pac::TSN.tscr().as_ptr() == 0x4023_5000; METADATA.pin_functions contains { pin: "P000", psel: 0, signal: "AN000" }
```

- [ ] **Step 2: Run them to see them fail**

Expected: assertion failures (there are no ASEL entries) and compile errors (no ADC_B/TSN).

- [ ] **Step 3: Parse the ASEL rows, add the blocks, regenerate (pinfunctions, extract, generate)**

- [ ] **Step 4: Run all `ra-data` tests and metapac-check, and build `embassy-ra`**

Expected: all pass. The YAML diff only adds `[0, …]` entries.

- [ ] **Step 5: Commit**

```bash
git -C ~/GitHub/ra-data commit -am "ra-data: analog pin functions, adc and tsn blocks"
```

---

### Task 2: clock, timing and channel maths (host-tested)

**Files:**
- Create: `embassy-ra/src/adc.rs`
- Modify: `embassy-ra/{src/lib.rs,build.rs}`

**Interfaces:**
- Consumes: Task 1's PSEL 0 entries.
- Produces:
  - `adc::Channel` (the conversion target): `pub struct Channel { cnvcs: u8 }` (`Copy`) with constructors:
    - `Channel::an(n: u8)` (pub(crate); users get analog-pin channels from Task 3's `AnalogPin::channel`);
    - `Channel::temperature()`, `Channel::vref()`;
    - `Channel::self_diagnosis(unit: Unit)` (pub(crate); see Task 3's `self_diagnosis`).
  - `pub enum Unit { Adc0, Adc1 }`.
  - `pub(crate) fn units(cnvcs: u8) -> (bool, bool)`: which units can convert the channel (Table 53.4/53.5).
  - `pub(crate) fn unit_for_scan(cnvcs: &[u8]) -> Result<Unit, Error>`: unit 0 unless some channel needs unit 1;
    `Err(UnitMismatch)` if both are needed.
  - `pub(crate) fn adclk_for(pclka: Hertz) -> Result<(u8 /*divisor 1..=5*/, Hertz), Hertz>`: the smallest divisor with
    ADCLK ≤ 50 MHz, also ≥ 25 MHz; else `Err(pclka)`.
  - `pub(crate) struct Timing { cst: u8, sst: [u16; 4] /*high-speed+diag, middle, low, internal*/, cal_sst: u16, cal_cst: u8 }`
    and `pub(crate) fn timing(adclk: Hertz) -> Timing`:
    - CST = ⌈100 ns × ADCLK⌉, at least 3;
    - SST from the Global Constraints' minimums, rounded up to whole states and at least 2.
  - `pub(crate) fn data_word(raw: u32) -> Result<u16, Error>`: DATA, or `Err(Conversion)` when ERR is set.
  - `pub fn celsius(code: u16, cal_m40: u16, cal_high: u16, high: CalPoint) -> f32` with
    `pub enum CalPoint { C105, C125 }`.
  - `pub enum Error { UnitMismatch, TooManyChannels, Conversion, Calibration }`.
  - `adc::AdcPin` (`pub trait AdcPin: gpio::Pin { fn channel(&self) -> u8; }`), generated by `build.rs` from PSEL 0
    entries named `AN0nn` (others such as IVCMP2 are skipped).

- [ ] **Step 1: Write the failing host tests** (in `adc.rs`)

```rust
#[test] fn adclk_for()          // 125 MHz → (3, 41_666_666 Hz); 100 MHz → (2, 50 MHz); 62.5 MHz → (2, 31.25 MHz); 20 MHz → Err(20 MHz); 300 MHz → Err(300 MHz) (/5 = 60 MHz > 50)
#[test] fn timing_at_41mhz()    // timing(41_666_666 Hz): cst 5 (120 ns); sst[0] = ⌈(24 ns + 1.6 × 120 ns) × 41.67 MHz⌉ = 9; sst[1] = 8 (180 ns); sst[2] = 17 (400 ns); sst[3] = 173 (4.15 µs); cal_sst = 9, cal_cst = 5
#[test] fn timing_at_31mhz()    // timing(31_250_000): cst 4 (128 ns); sst[3] = 130; all sampling times ≥ their minimum
#[test] fn units()              // AN000 → (true, false); AN006 → (false, true); AN016 → (true, true); 0x64, 0x65 → (true, true); 0x60 → (true,false); 0x61 → (false,true)
#[test] fn unit_for_scan()      // [AN016, 0x65] → Adc0; [AN006, AN016] → Adc1; [AN000, AN006] → Err(UnitMismatch); [] → Adc0
#[test] fn data_word()          // 0x0000_0ABC → Ok(0xABC); 0x8000_0ABC → Err(Conversion)
#[test] fn celsius()            // celsius(cal_m40, cal_m40, cal_hi, C105) == -40.0; (cal_hi, ..) == 105.0; midpoint → 32.5 (±0.01)
```

- [ ] **Step 2: Run them to see them fail**

Expected: compile errors.

- [ ] **Step 3: Implement the pure functions, `Channel`, `Unit`, `Error`, and the `AdcPin` generation**

- [ ] **Step 4: Run the host tests and the target build**

Expected: pass, and `AdcPin` impls are generated (P000 → channel 0).

- [ ] **Step 5: Commit**

```bash
git add embassy-ra && git commit -m "embassy-ra: adc clock, timing and channel maths, analog pin traits"
```

---

### Task 3: the blocking driver, calibration and internal channels

**Files:**
- Modify: `embassy-ra/src/adc.rs`
- Test: `tests/ra/src/bin/{adc_diag,adc_vref,adc_temp,adc_pin}.rs`

**Interfaces:**
- Consumes: Task 2.
- Produces:
  - `pub struct Config {}` (`#[non_exhaustive]`, `Default`; nothing to set yet: SAR, 12-bit).
  - `Adc<'d, Blocking>::new_blocking(peri: Peri<'d, ADC_B>, config: Config) -> Self`. It:
    - claims ADC_B and clears MSTPD21;
    - sets ADCLK (`adclk_for(rcc::clocks().pclka)`, panicking "embassy-ra: PCLKA {} can't give ADCLK 25–50 MHz");
    - sets ADMDR to SAR/single, CST and SST0..3 from `timing`, and ADCALSTCR;
    - waits 2 µs;
    - calibrates unit 0 then unit 1 (b0, then b1, each waiting for CALENDF with a bounded poll that panics), and
      panics "embassy-ra: ADC calibration error" if ADERSR is set.
  - `Drop`: ADSTOPR both units, ADCLKENR.CKEN = 0 (wait CLKSR = 0), MSTPD21 set, release the claim.
  - `pub struct AnalogPin<'d>` from `AnalogPin::new(pin: Peri<'d, impl AdcPin>)`:
    - claims the pin, sets PMR = 0, PDR = 0, PSEL = 0, then ASEL = 1;
    - `Drop` restores the pin's reset value through gpio's existing reset path (`pfs_reset_value`) and releases it;
    - `fn channel(&self) -> Channel`.
  - `pub struct Temperature<'d>` from `Temperature::new(tsn: Peri<'d, TSN>, high: CalPoint)`: clears MSTPD22, sets
    TSEN, waits 30 µs, then sets TSOE. `Drop` clears TSCR and sets MSTPD22.
  - Reads:
    - `fn blocking_read(&mut self, ch: Channel) -> Result<u16, Error>`: 12-bit unsigned.
    - `fn blocking_read_many(&mut self, chs: &[Channel], out: &mut [u16]) -> Result<(), Error>`: one scan, ≤ 8
      channels, panics if the lengths differ.
    - `fn blocking_temperature(&mut self, t: &mut Temperature) -> Result<f32, Error>`.
    - `fn blocking_self_diagnosis(&mut self, unit: Unit, mode: Diag) -> Result<i16, Error>` with
      `pub enum Diag { Zero, NegativeFull, PositiveFull }` (DIAGVAL 0b100/0b101/0b110). The conversion is 16-bit
      signed and differential, as Tables 53.19/53.20 require.
  - `Channel::vref()` sets ADREFCR.VDE for the scan and clears it after.
  - Each read:
    - programs virtual channels 0..k (ADCHCR, ADDOPCRA = 0, ADDOPCRC with format and sign), and clears the rest of
      virtual channels 0..8 (SGSEL 0);
    - sets SGADS0, SGRE0 and DIAGVAL;
    - clears SCENDF0, writes ADSTR0, and polls SCENDF0 with a bounded poll;
    - reads ADDRn or ADEXDRk through `data_word`.

- [ ] **Step 1: Write the failing hardware tests**

- **`adc_diag`:** `blocking_self_diagnosis` for each of Adc0 and Adc1 × each mode:
  - Zero within ±256 of 0;
  - NegativeFull ≤ −32768 + 256;
  - PositiveFull ≥ 32767 − 256.
  - The three readings are logged.
- **`adc_vref`:** `blocking_read(Channel::vref())` gives a code whose voltage, at VREFH 3.3 V (code × 3.3 / 4096), is
  in 0.74–0.88 V. The test reads it 16 times: the spread is ≤ 16 codes.
- **`adc_temp`:**
  - `TSCDR2 < TSCDR`, both non-zero and < 4096;
  - `blocking_temperature` is within 10–85 °C;
  - two readings 10 ms apart differ by < 3 °C.
- **`adc_pin`:**
  - `AnalogPin::new(p.P000)`: P000's PmnPFS has ASEL = 1, PMR = 0, PDR = 0, PSEL = 0, and `channel()` reads Ok (the
    value isn't checked: the pin is unconnected).
  - After drop, PmnPFS is back to its reset value (PIDR masked).
  - `blocking_read_many(&[vref, temperature, pin channel], ..)` returns three Ok values, and vref matches a lone vref
    read within 16 codes.

- [ ] **Step 2: Run them to see them fail**

Expected: compile errors.

- [ ] **Step 3: Implement the blocking driver, `AnalogPin` and `Temperature`**

Add `pub(crate) fn set_analog(pin)` / reuse in `gpio.rs` next to `PeripheralPin` for the ASEL sequence.

- [ ] **Step 4: Run Task 3's tests and the GPIO tests** (`gpio`, `gpio_reset_state`, `pfs_relocked`; `gpio.rs` changes)

Expected: all `Test OK`.

- [ ] **Step 5: Commit**

```bash
git add embassy-ra tests && git commit -m "embassy-ra: blocking adc reads with self-calibration, analog pins, internal channels"
```

---

### Task 4: async reads

**Files:**
- Modify: `embassy-ra/src/adc.rs`
- Test: `tests/ra/src/bin/adc_async.rs`

**Interfaces:**
- Consumes: Task 3.
- Produces:
  - `Adc<'d, Async>::new(peri, _irq: impl Binding<I, adc::InterruptHandler>, config)`. It binds event 0x34D
    (`ADC_ADI0`) to `I`'s slot and sets ADINTCR.ADIE0.
  - The blocking reads stay available in async mode too.
  - `async fn read(&mut self, ch: Channel) -> Result<u16, Error>`, `async fn read_many(..)`,
    `async fn temperature(..)`.
  - `InterruptHandler`: `icu::clear` first, then wake. The future checks SCENDF0 itself.
  - Dropping a read mid-scan:
    - an `OnDrop` writes ADSTOPR for the scan's unit, waits for ADSR.ADACTx = 0 (bounded);
    - then clears SCENDF0 and the slot's pending IR.
  - `Drop` unbinds the slot.

- [ ] **Step 1: Write the failing hardware test `adc_async`**

- vref, async vs blocking, within 16 codes;
- `read_many` of [vref, temperature] → two Ok values;
- `read_many` of P000's channel (AN000, unit 0) and the channel of the pin carrying AN006 (unit 1; its pin is in the
  pin-function YAML) → `Err(UnitMismatch)`, with ADSR showing no conversion started.
- `read_many` with 9 channels → `Err(TooManyChannels)`;
- `poll_once(adc.read(Channel::temperature()))` returns Pending and the future is dropped. Then ADSR.ADACT0 reads 0,
  SCENDF0 reads 0, and the next async vref read completes with a correct value;
- the `Adc` is dropped and recreated, then a vref read works.

- [ ] **Step 2: Run it to see it fail**

Expected: compile errors.

- [ ] **Step 3: Implement async mode**

- [ ] **Step 4: Run every ADC test, then the full suite** (end of plan: all single-core and dual-core tests, host
  tests, examples)

Expected: all `Test OK`.

- [ ] **Step 5: Update `embassy-ra/README.md` (the ADC section) and commit**

```bash
git add embassy-ra tests && git commit -m "embassy-ra: async adc reads"
```

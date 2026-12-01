# embassy-ra milestone 3d: IIC (I²C) — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** An Embassy I²C master driver for the RA8M2's IIC0–IIC2: blocking and interrupt-driven async `write`,
`read` and `write_read`, with `embedded-hal` 1.0 `I2c` and `embedded-hal-async` `I2c`. A NACKed address, a stuck bus
and a lost arbitration each return an error instead of hanging. It is proven on the EK-RA8M2 with no device wired: an
empty bus NACKs every address, and an SCL pin forced low makes a stuck bus.

**Architecture:**
- **ra-data:** the SVD's IIC block has only ICCR1, so ra-data adds the rest from section 39.2 with a transform. The
  pin-function table's PSEL 7 entries `SCLn_x` / `SDAn_x` become `i2c::SclPin<T>` / `SdaPin<T>`. The SCI simple-I²C
  functions share those names at PSEL 4 and 5 and are excluded.
- **Driver:** `i2c::I2c<'d, M: Mode>`:
  - computes CKS/BRH/BRL from `rcc::clocks().pclkb`, never faster than asked;
  - follows the manual's master procedures (39.3.3, 39.3.4) with the SCL synchronous circuit and one-stage noise
    filter on;
  - uses the hardware timeout (TMOE, 39.12.1) for a stuck SCL, and NACK suspension (NACKE) for a NACK.
- **Async:** each of the instance's four events (RXI, TXI, TEI, EEI) is bound to its own slot, with its own handler
  type, so the bindings resolve unambiguously. The handler masks its source in ICIER and wakes the instance's waker.

**Tech Stack:** as milestones 3a–3c, plus `embedded-hal` 1.0 `i2c` and `embedded-hal-async` (both already
dependencies).

**Spec:** `docs/superpowers/specs/2026-12-01-embassy-ra-design.md`: v1 scope "Panel: IIC (I²C), SPI, ADC", "Driver
APIs … async and blocking variants, and `embedded-hal` 1.0 and `embedded-hal-async` traits". The last of the four
milestone 3 plans. Testing is NACK-only, with no wired device (Kate, 2026-12-01). Builds on branch `ra/m3-adc`.

## Global Constraints

- Everything from milestones 1–3c holds:
  - MIT OR Apache-2.0; never open `ra-hal` / `ra-metapac`; Secure only;
  - commit messages short and lowercase; never push;
  - cite manual sections;
  - no allocation, locks or blocking in interrupt handlers;
  - a final review whose findings are all fixed, Minors included.
- Branch `ra/m3-iic` from `ra/m3-adc`; `ra-data` on its `main`.
- Manual: `~/Skyline/ra8m2_som/docs/reference/mcu/ra8m2-group-users-manual-hardware/`:
  - ch45 IIC (section 39), ch26 I/O ports (20.6), ch20 ICU (Table 14.5), ch17 MSTP;
  - ch68 IIC timing (look up the SCL low/high minimums the bit-rate code must meet).
- **Instances:** IIC0 at 0x4025_E000, IIC1 at +0x100, IIC2 at +0x200, all 8-bit registers. IIC0WU (the wakeup unit)
  is out of scope.
- **Registers (39.2, offsets):**
  - ICCR1 0x00: SDAI 0, SCLI 1, SDAO 2, SCLO 3, SOWP 4, CLO 5, IICRST 6, ICE 7.
  - ICCR2 0x01: ST 1, RS 2, SP 3, TRS 5, MST 6, BBSY 7.
  - ICMR1 0x02: BC 2:0, BCWP 3, CKS 6:4 (IICφ = PCLKB / 2^CKS), MTWP 7.
  - ICMR2 0x03: TMOS 0, TMOL 1, TMOH 2, SDDL 6:4, DLCS 7.
  - ICMR3 0x04: NF 1:0, ACKBR 2, ACKBT 3, ACKWP 4, RDRFS 5, WAIT 6, SMBS 7.
  - ICFER 0x05: TMOE 0, MALE 1, NALE 2, SALE 3, NACKE 4, NFE 5, SCLE 6, FMPE 7.
  - ICSER 0x06 (slave address enables; 0 for master only).
  - ICIER 0x07: TMOIE 0, ALIE 1, STIE 2, SPIE 3, NAKIE 4, RIE 5, TEIE 6, TIE 7.
  - ICSR1 0x08.
  - ICSR2 0x09: TMOF 0, AL 1, START 2, STOP 3, NACKF 4, RDRF 5, TEND 6, TDRE 7. TMOF to TEND clear by writing 0.
  - SARLy 0x0A + 2y, SARUy 0x0B + 2y.
  - ICBRL 0x10 (BRL 4:0, bits 7:5 written 1), ICBRH 0x11 (BRH 4:0, bits 7:5 written 1).
  - ICDRT 0x12, ICDRR 0x13.
- **Bit rate (39.2.16):** with SCLE = 1 and NFE = 1 (nf = 1 stage):
  - CKS ≠ 0: rate = IICφ / ((BRH + 2 + nf) + (BRL + 2 + nf) + (tr + tf) × IICφ);
  - CKS = 0: the same with +3 in place of +2.
  - BRH ≥ nf + 1 when NFE = 1.
  - Under `pll_1ghz`, PCLKB is 62.5 MHz (system clock / 16).
- **Initial settings (39.3.2):** ICE = 0; IICRST = 1; ICE = 1; set SARLy, SARUy, ICSER, ICMR1, ICBRH, ICBRL and the
  rest; IICRST = 0.
- **Master procedures (39.3.3, 39.3.4, Figs 39.6, 39.10, 39.11):**
  - check BBSY = 0, then ST = 1;
  - wait for TDRE, then write the address byte; NACKF → SP;
  - write data on TDRE, then wait for TEND, then SP;
  - receive: a dummy read of ICDRR; ACKBT = 1 (with ACKWP) before the last byte, WAIT = 1; SP before reading the last
    byte;
  - after STOP, clear NACKF and STOP;
  - restart (39.11.2): RS = 1 after TEND.
- **Events (Table 14.5):** RXI/TXI/TEI/EEI are IIC0 0x09C–0x09F, IIC1 0x0A1–0x0A4, IIC2 0x0A6–0x0A9. (EEI covers
  TMO/AL/START/STOP/NACK, per ICIER.)
- **Module stop:** MSTPCRB.MSTPB9 (IIC0), MSTPB8 (IIC1), MSTPB7 (IIC2).
- **Pins (pin-function YAML, PSEL 7):**
  - group A: IIC0 SCL0_A P410 / SDA0_A P409; IIC1 SCL1_A P512 / SDA1_A P511; IIC2 SCL2_A P709 / SDA2_A P708;
  - group B: IIC0 SCL0_B P408 / SDA0_B P407; IIC1 SCL1_B P205 / SDA1_B P204; IIC2 SCL2_B P515 / SDA2_B P514.
  - One IIC's pins must share a group (20.6).
- **Timeout (39.12.1):** TMOE = 1, long mode (TMOS = 0, a 16-bit count of IICφ), TMOL = TMOH = 1. It flags SCL stuck
  low or high while the bus is busy in master mode, or while a start condition is pending on a free bus. ICCR1.IICRST
  recovers the module (39.12.3).

## Review Focus

1. **A device that holds SCL low forever (stuck bus), or SDA low before a start:**
   - Every operation returns `Err(Error::Timeout)` or `Err(Error::BusBusy)` within a bounded time (the hardware
     timeout, or a bounded BBSY wait). It never hangs.
   - The driver resets the module (IICRST), so a following transfer on a healthy bus works.
   - Pinned in Task 3 (`i2c_stuck`).
2. **A NACK on a data byte, not on the address:** `Err(Error::Nack(NackSource::Data))`, a stop condition issued, and
   the bus released, the same as an address NACK. The board can't show a data NACK (nothing ACKs the address), so a
   host test of the error mapping pins it in Task 2 (`classify`). The hardware NACK test covers the shared stop path.
3. **Zero-length operations:**
   - `write(addr, &[])` sends just the address. It is the usual probe: `Ok` on ACK, `Nack(Address)` on NACK.
   - `read(addr, &mut [])` is rejected with `Err(Error::ZeroLengthRead)`: a master receive must clock at least one
     byte (39.3.4).
   - Pinned in Task 3 (`i2c_nack`).
4. **A requested bus speed the divider can't hit exactly, or above 1 MHz:**
   - The rate is the fastest at or below the request, and meets the SCL low/high minimums of its mode (Standard ≤
     100 kHz, Fast ≤ 400 kHz, Fast-mode Plus ≤ 1 MHz).
   - Above 1 MHz the request is clamped to 1 MHz.
   - `frequency()` reports the actual rate.
   - Pinned in Task 2 (host tests `bit_rate_*`).
5. **An async transfer dropped mid-way:** a stop condition is requested if the driver is still master, the module is
   reset if the bus doesn't free within the timeout, interrupts are masked, and the next transfer works. Pinned in
   Task 4 (`i2c_async`, `poll_once` then drop, then a NACK probe that returns promptly).

---

## File Structure

| File | Responsibility |
|---|---|
| `~/GitHub/ra-data/data/transforms/iic.yaml`, `ra-data-gen/src/extract.rs`, `metapac-check/src/lib.rs` | the IIC block's registers |
| `embassy-ra/build.rs` | `SclPin`/`SdaPin` impls from PSEL 7 `SCLn_x`/`SDAn_x` |
| `embassy-ra/src/i2c.rs` | `I2c`, `Config`, `Error`, bit-rate maths, pin traits, blocking and async master, `embedded-hal` impls |
| `embassy-ra/src/gpio.rs` | `PeripheralPin` gains a pull-up option |
| `tests/ra/src/bin/{i2c_nack,i2c_stuck,i2c_pins,i2c_async}.rs` | hardware tests |

---

### Task 1: the IIC registers in ra-data

**Files:**
- Create: `~/GitHub/ra-data/data/transforms/iic.yaml`
- Modify: `~/GitHub/ra-data/ra-data-gen/src/extract.rs` (`("IIC0", "iic_v1")` in BLOCKS),
  `metapac-check/src/lib.rs`

**Interfaces:**
- Produces:
  - block `iic_v1` with every register in the Global Constraints' list, each 8-bit. SARL and SARU are 3-element
    arrays, stride 2.
  - Fieldsets carry the bits listed above.
  - pac instances `IIC0`, `IIC1`, `IIC2`. IIC0WU stays out of BLOCKS.

- [ ] **Step 1: Write the failing test**

```rust
// metapac-check
#[test] fn iic_registers() // pac::IIC1.icsr2().as_ptr() == 0x4025_E109; pac::IIC0.icbrh().as_ptr() == 0x4025_E011; pac::IIC2.icdrr().as_ptr() == 0x4025_E213; pac::IIC0.sarl(2).as_ptr() == 0x4025_E00E
```

- [ ] **Step 2: Run it to see it fail**

Expected: compile error (no `IIC0`, or no `icsr2`).

- [ ] **Step 3: Add the transform and the block; extract and generate**

- [ ] **Step 4: Run all `ra-data` tests and metapac-check, and build `embassy-ra`**

Expected: pass.

- [ ] **Step 5: Commit**

```bash
git -C ~/GitHub/ra-data commit -am "ra-data: iic registers (the svd has only iccr1)"
```

---

### Task 2: bit rate, errors and pin traits (host-tested)

**Files:**
- Create: `embassy-ra/src/i2c.rs`
- Modify: `embassy-ra/{src/lib.rs,build.rs}`

**Interfaces:**
- Consumes: Task 1's pac; the pin-function metadata.
- Produces:
  - `pub struct Config { pub frequency: Hertz /* default 100 kHz */, pub pullup: bool /* internal pull-ups on SCL/SDA, default false */ }`,
    `#[non_exhaustive]`, with `Default`.
  - `pub enum Error { Nack(NackSource), Timeout, BusBusy, ArbitrationLost, ZeroLengthRead }` and
    `pub enum NackSource { Address, Data }`, with an `embedded_hal_1::i2c::Error` impl (ErrorKind
    NoAcknowledge(Address/Data), Bus, ArbitrationLoss, Other).
  - `pub(crate) struct BitRate { cks: u8, brh: u8, brl: u8, actual: Hertz }` and
    `pub(crate) fn bit_rate(pclkb: Hertz, want: Hertz) -> BitRate`:
    - formulas (4)/(5) or (2)/(3) for SCLE = 1, NFE = 1, nf = 1, with tr = tf = 0, so the real rate can only be
      lower;
    - the fastest rate ≤ min(want, 1 MHz) whose SCL low and high times meet the mode minimums (from ch68's IIC
      timing table: the implementer copies them, citing the table);
    - BRH, BRL ≤ 31 and BRH ≥ 2.
  - `pub(crate) fn classify(icsr2: u8, address_phase: bool) -> Option<Error>`: TMOF → Timeout, AL → ArbitrationLost,
    NACKF → Nack(Address or Data), else None.
  - `i2c::Instance` (sealed): `regs()`, MSTPB bit, the four events, a claim index, a per-instance `State` (waker).
  - Pin traits `SclPin<T>`, `SdaPin<T>` with `psel()` and `group()`, generated from PSEL 7 entries whose signal is
    `SCL<n>_<g>` / `SDA<n>_<g>` (n = 0–2 → IIC0–IIC2), for pins and instances in this build.

- [ ] **Step 1: Write the failing host tests** (in `i2c.rs`)

```rust
#[test] fn bit_rate_standard()   // bit_rate(62.5 MHz, 100 kHz): actual ≤ 100 kHz and ≥ 90 kHz; SCL low/high times (from the formula) meet the Standard-mode minimums
#[test] fn bit_rate_fast()       // 400 kHz: actual ≤ 400 kHz and ≥ 360 kHz; Fast-mode minimums met
#[test] fn bit_rate_fast_plus()  // 1 MHz: actual ≤ 1 MHz; Fm+ minimums met; 3 MHz requested → the same as 1 MHz
#[test] fn bit_rate_slow()       // 10 kHz at 62.5 MHz: actual ≤ 10 kHz (a large CKS), BRH/BRL ≤ 31
#[test] fn bit_rate_never_above() // for want in [50k, 123k, 333k, 401k, 777k] at PCLKB 62.5 MHz and 31.25 MHz: actual ≤ want
#[test] fn classify()            // TMOF → Timeout; AL → ArbitrationLost; NACKF with address_phase → Nack(Address), without → Nack(Data); 0 → None; TMOF|NACKF → Timeout (timeout wins)
```

- [ ] **Step 2: Run them to see them fail**

Expected: compile errors.

- [ ] **Step 3: Implement the pure parts, `Instance`, the pin traits and their generation**

- [ ] **Step 4: Run the host tests and the target build**

Expected: pass, and the generated impls include `SclPin<IIC1> for P512` (group A) and none of the SCI entries.

- [ ] **Step 5: Commit**

```bash
git add embassy-ra && git commit -m "embassy-ra: i2c bit rate, errors and pin traits"
```

---

### Task 3: the blocking master

**Files:**
- Modify: `embassy-ra/src/{i2c.rs,gpio.rs}`
- Test: `tests/ra/src/bin/{i2c_nack,i2c_stuck,i2c_pins}.rs`

**Interfaces:**
- Consumes: Task 2.
- Produces:
  - `I2c<'d, Blocking>::new_blocking(peri: Peri<'d, T>, scl: Peri<'d, impl SclPin<T>>, sda: Peri<'d, impl SdaPin<T>>, config: Config) -> Self`.
    It panics on mixed groups (20.6), as SPI does, and:
    - claims the instance and pins;
    - routes the pins (PSEL 7), with PCR from `config.pullup`; `gpio::PeripheralPin::new` gains a pull-up option;
    - clears the MSTPB bit and runs 39.3.2's initial settings:
      - ICMR1.CKS and ICBRH/ICBRL from `bit_rate(rcc::clocks().pclkb, …)`;
      - ICFER = SCLE | NFE | NACKE | MALE | TMOE; ICMR3.NF = 0 (one stage);
      - ICMR2 = TMOL | TMOH, long mode;
      - ICSER = 0, ICIER = 0.
  - Drop: ICE = 0, pins reset, MSTPB set, claim released.
  - `fn blocking_write(&mut self, addr: u8, bytes: &[u8]) -> Result<(), Error>`,
    `fn blocking_read(&mut self, addr: u8, buf: &mut [u8]) -> Result<(), Error>`,
    `fn blocking_write_read(&mut self, addr: u8, bytes: &[u8], buf: &mut [u8]) -> Result<(), Error>` (a restart
    between them), all 7-bit addresses.
  - `fn frequency(&self) -> Hertz`.
  - `embedded_hal_1::i2c::I2c` (`transaction` with the Operation list: a restart between operations of a different
    direction; consecutive same-direction operations merged, as embedded-hal specifies).
  - Error handling:
    - before ST: BBSY = 1 for longer than 10 byte times → `Err(BusBusy)`;
    - every wait checks ICSR2 through `classify`, the hardware timeout included;
    - on any error: SP if still master; then wait for STOP (bounded); if the bus still isn't free, IICRST
      (ICE = 1, IICRST = 1, then 0) to recover;
    - clear NACKF and STOP.
  - Waits are bounded: a poll count derived from the timeout period, then a panic naming the state, in case even the
    hardware timeout fails.

- [ ] **Step 1: Write the failing hardware tests**

Every test uses IIC1 on P512 (SCL1_A) and P511 (SDA1_A) with `pullup: true`. The test first checks the lines idle high
(ICCR1.SCLI = SDAI = 1). If they don't, the pins carry something on the EK-RA8M2: the implementer switches to another
group from the Global Constraints and records a ruling.
- **`i2c_nack`:**
  - `blocking_write(0x55, &[1, 2])` → `Err(Nack(Address))`;
  - `blocking_read(0x55, &mut [0; 2])` → `Err(Nack(Address))`;
  - `blocking_write_read(0x55, ..)` → `Err(Nack(Address))`;
  - `blocking_write(0x55, &[])` → `Err(Nack(Address))` (the probe);
  - `blocking_read(0x55, &mut [])` → `Err(ZeroLengthRead)`;
  - a scan of addresses 0x08–0x77 logs any that ACK (none are expected on the bare bus; any ACK is logged and only
    0x55 is asserted NACK);
  - after all of that, ICCR2.BBSY = 0 and MST = 0 (bus released, slave mode);
  - each NACK returns within 1 ms at 100 kHz (DWT);
  - `embedded_hal_1::i2c::I2c::write` returns an error of kind `NoAcknowledge(Address)`.
- **`i2c_stuck`:**
  - with the driver up, the test forces SCL low by writing P512's PmnPFS directly through the pac: PMR = 0, PDR = 1,
    PODR = 0 (the pin drives low while the IIC thinks it owns it);
  - `blocking_write(0x55, &[1])` returns `Err(Timeout)` or `Err(BusBusy)` within 50 ms (DWT);
  - P512 is restored (PMR = 1, PDR = 0);
  - `blocking_write(0x55, &[1])` again returns `Err(Nack(Address))` (recovered).
- **`i2c_pins`:**
  - while the driver is alive, P512/P511 read PSEL 7, PMR 1, PCR 1;
  - after drop, their reset values;
  - `i2c::__test_check_groups` refuses SCL1_A with SDA1_B (P204).
  - `frequency()` ≤ 100 kHz by default, ≤ 400 kHz when asked for 400 kHz.

- [ ] **Step 2: Run them to see them fail**

Expected: compile errors.

- [ ] **Step 3: Implement the blocking master, Drop, recovery and the `embedded-hal` impl**

- [ ] **Step 4: Run Task 3's tests and the GPIO and SPI pin tests** (`gpio.rs` changed)

Expected: all `Test OK`.

- [ ] **Step 5: Commit**

```bash
git add embassy-ra tests && git commit -m "embassy-ra: blocking i2c master, nack and stuck-bus errors, embedded-hal i2c"
```

---

### Task 4: the async master

**Files:**
- Modify: `embassy-ra/src/i2c.rs`
- Test: `tests/ra/src/bin/i2c_async.rs`

**Interfaces:**
- Consumes: Task 3.
- Produces:
  - Handlers `RxiHandler<T>`, `TxiHandler<T>`, `TeiHandler<T>`, `EeiHandler<T>`, each a distinct type. Each clears its
    ICU IR, masks its own ICIER source (RIE / TIE / TEIE / NAKIE|ALIE|TMOIE|SPIE), and wakes `T`'s waker.
  - `I2c<'d, Async>::new<IR, IT, ITE, IE>(peri, scl, sda, irqs: impl Binding<IR, RxiHandler<T>> + Binding<IT, TxiHandler<T>> + Binding<ITE, TeiHandler<T>> + Binding<IE, EeiHandler<T>> + 'd, config)`.
    It binds T's four events to the four slots and unmasks them.
  - `async fn write`, `async fn read`, `async fn write_read`: the same procedure as the blocking ones. Each wait
    enables the ICIER bits for its flag plus the error set (NAKIE, ALIE, TMOIE, SPIE), then awaits the flag or an
    error.
  - `embedded_hal_async::i2c::I2c`.
  - Dropping a transfer: an `OnDrop` masks ICIER, requests SP if MST = 1, waits for the bus to free (bounded, by the
    hardware timeout), resets the module if it doesn't, and clears the flags.
  - Drop unbinds the four slots.
  - Blocking methods stay available in async mode.

- [ ] **Step 1: Write the failing hardware test `i2c_async`**

- the NACK cases of `i2c_nack`, async: `Err(Nack(Address))` for write, read and write_read;
- `embedded_hal_async` write → `NoAcknowledge(Address)`;
- the stuck-SCL case of `i2c_stuck`, async → `Err(Timeout | BusBusy)` within 50 ms, then recovery;
- `poll_once(i2c.write(0x55, &[0; 64]))` is Pending; the future is dropped. Then BBSY = 0 within 10 ms, ICIER = 0,
  and an async probe of 0x55 returns `Err(Nack(Address))` within 1 ms;
- the driver is dropped and recreated, then a probe works.

- [ ] **Step 2: Run it to see it fail**

Expected: compile errors.

- [ ] **Step 3: Implement async mode**

- [ ] **Step 4: Run every I2C test, then the full suite** (end of plan, and of milestone 3)

Expected: all `Test OK`.

- [ ] **Step 5: Update `embassy-ra/README.md` (the I2C section) and commit**

```bash
git add embassy-ra tests && git commit -m "embassy-ra: async i2c master"
```

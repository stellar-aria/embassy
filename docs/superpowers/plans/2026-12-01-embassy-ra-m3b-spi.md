# embassy-ra milestone 3b: SPI — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** An Embassy SPI master driver for the RA8M2's SPI0/SPI1, with blocking, interrupt-driven async and DMA
transfers, `embedded-hal` 1.0 traits, and pin routing from a generated pin-function table. Every piece is proven on the
EK-RA8M2 without wiring, through the SPI's internal loopback.

**Architecture:**
- **Pin-function table:** `ra-data` gains it, generated from the User's Manual's "Register settings for input/output
  pin function" tables (Tables 20.8 onward): for each pin, each PSEL code and the signal it selects. It lands in the
  metapac metadata. `embassy-ra`'s build script turns it into pin traits (`spi::SckPin<T>`, `MosiPin<T>`,
  `MisoPin<T>`, `CsPin<T>`) carrying the PSEL code and the pin group (`_A`/`_B`/`_C`).
- **Driver:** `spi::Spi<'d, M: Mode>` follows `embassy-stm32`'s shape: `Blocking`/`Async` modes, `Config`, and
  `transfer`/`read`/`write`/`transfer_in_place`. Async transfers move data with two DMA channels (TX paced by
  `SPIn_SPTI`, RX by `SPIn_SPRI`) and complete on the RX DMA.
- **Tests:** the SPI's loopback mode (SPCR2.SPLP2: received data = transmitted data) proves transfers, word sizes,
  modes and bit rate. Pin routing is proven by reading PmnPFS back.

**Tech Stack:** as milestone 3a, plus `embedded-hal` 1.0 (`SpiBus`) and `embedded-hal-async`.

**Spec:** `docs/superpowers/specs/2026-12-01-embassy-ra-design.md`: v1 scope "Panel: IIC (I²C), SPI, ADC",
"Driver APIs … follow Embassy conventions … async and blocking variants, and `embedded-hal` 1.0 and
`embedded-hal-async` traits", and "Left to the builder: the source of the pin-function tables". Second of the four
milestone 3 plans. Builds on branch `ra/m3-dma`.

## Global Constraints

- Everything from milestones 1–3a holds:
  - MIT OR Apache-2.0; never open `ra-hal` / `ra-metapac`; Secure only;
  - commit messages short and lowercase; never push;
  - cite manual sections;
  - no allocation, locks or blocking in interrupt handlers;
  - a final review whose findings are all fixed, Minors included (Kate, 2026-12-01).
- Branch `ra/m3-spi` from `ra/m3-dma`; `ra-data` on its `main`.
- Manual: `~/Skyline/ra8m2_som/docs/reference/mcu/ra8m2-group-users-manual-hardware/`; ch49 SPI (section 43), ch26
  I/O ports (section 20), ch20 ICU, ch17 MSTP.
- **Instances (SVD):** SPI0_B at 0x4035_C000, SPI1_B at 0x4035_C100. Their signals are named with A for SPI0 and B for
  SPI1 (MOSIA, RSPCKB, …).
- **Registers (SVD offsets):**
  - SPDR 0x00, SPDECR 0x04, SPCR 0x08, SPCR2 0x0C, SPCR3 0x10, SPCMD0..7 0x14 (stride 4);
  - SPDCR 0x40, SPDCR2 0x44, SPSR 0x50, SPTFSR 0x58, SPRFSR 0x5C, SPSRC 0x68, SPFCR 0x6C.
- **SPCR (43.2.3):**
  - SPE 0; SPEIE 16; SPRIE 17; SPTIE 20; CENDIE 21;
  - SPMS 24 (0 = 4-wire); SPFRF 25 (0 = Motorola); TXMD 29:28 (00 = full duplex);
  - MSTR 30; BPEN 31 (1 = TCLK is PCLK, synchronization bypassed).
- **SPCR2:** SPLP2 bit 17 = loopback with received data = transmitted data (43.2.4).
- **SPCR3:**
  - SSLnP polarity bits 3:0;
  - SPBR 15:8;
  - SPSLN 26:24 (0 = one command).
- **SPCMD0:**
  - CPHA 0, CPOL 1, BRDV 3:2, LSBF 12;
  - SPB 20:16 = bits − 1 (0x07 = 8 bits, 0x0F = 16, 0x1F = 32), SSLA 26:24 (which SSL asserts).
- **SPDCR:** SPFC 9:8, frames per transfer = SPFC + 1.
- **Status (SPSR):**
  - SPRF 31, CENDF 30, SPTEF 29, UDRF 28, PERF 27, MODF 26, IDLNF 25, OVRF 24.
  - Flags clear by writing 1 to the matching SPSRC bit (43.2.13).
- **FIFO:** 4 stages each way; SPFCR.SPFRST clears it.
- **Bit rate (43.2.5):** bit rate = TCLK / (2 × (SPBR + 1) × 2^BRDV). TCLK = PCLKA with BPEN = 1. That is 125 MHz under
  `pll_1ghz`, so 62.5 Mbit/s at most.
- **Module stop:** MSTPCRB.MSTPB19 (SPI0), MSTPB18 (SPI1) (11.2).
- **Events (Table 14.5):** SPI0_SPRI 0x318, SPI0_SPTI 0x319, SPI0_SPII 0x31A, SPI0_SPEI 0x31B, SPI0_SPCEND 0x31C. The
  implementer looks up SPI1's and cites the table.
- **Pin functions (20.6):**
  - PSEL is set while PMR = 0, then PMR = 1.
  - SPI signals have PSEL 0b00110.
  - Pins whose names carry a suffix (_A/_B/_C) must all use the same suffix within one SPI (the "Pin group").
- **Pin-function source:** the manual's per-port tables "Register settings for input/output pin function (PORTn)", one
  row per PSEL code. Parsing them is part of Task 1. The result is committed as data
  (`data/chips/R7KA8M2JF-pinfunctions.yaml`), like the register YAML.

## Review Focus

1. **Pins from two pin groups on one SPI** (SCK from _A, MOSI from _B): rejected at construction (panic naming both),
   per 20.6, not a silently dead bus. Pinned in Task 3 (`spi_pins` asserts `spi::check_groups` returns `Err` for the
   mixed-group case; the constructor panics on that `Err`).
2. **A requested bit rate the divider can't hit exactly:** the driver picks the fastest rate at or below the request
   (never above) and `Spi::frequency()` reports the actual rate. Pinned in Task 2 (host tests on `divider_for`).
3. **Transfers longer than the FIFO and of odd length, and `transfer` with `read.len() != write.len()`:** the extra
   reads come back as 0 for a shorter write, and extra writes are discarded for a shorter read, as `embedded-hal`
   specifies. Pinned in Task 3 (`spi_loopback`, mismatched lengths).
4. **An async transfer dropped mid-way:** both DMA channels stop, SPE is cleared, and the FIFOs are reset, so the next
   transfer starts clean. Pinned in Task 4 (`spi_dma_cancel`).
5. **SPI clocks after the clock config changes** (a slower PCLKA): the divider is computed from `rcc::clocks().pclka`
   at construction, not assumed to be 125 MHz. Pinned in Task 2 (host test `divider_for` at 62.5 MHz PCLKA).

---

## File Structure

| File | Responsibility |
|---|---|
| `~/GitHub/ra-data/ra-data-gen/src/pinfunctions.rs`, `data/chips/R7KA8M2JF-pinfunctions.yaml`, `ra-data-gen/tests/pinfunctions.rs` | parse the manual's PSEL tables into data; checks |
| `~/GitHub/ra-data/ra-data-gen/src/{extract.rs,generate.rs}` | `spi_v1` block; `metadata.pin_functions` |
| `embassy-ra/build.rs` | pin trait impls from `pin_functions` |
| `embassy-ra/src/spi.rs` | `Spi`, `Config`, `Mode`, pin traits, divider math, blocking/async/DMA transfers, `embedded-hal` impls |
| `tests/ra/src/bin/{spi_loopback,spi_modes,spi_rate,spi_pins,spi_dma,spi_dma_cancel}.rs` | hardware tests |

---

### Task 1: pin-function table and the SPI block in ra-data

**Files:**
- Create: `~/GitHub/ra-data/ra-data-gen/src/pinfunctions.rs`, `ra-data-gen/tests/pinfunctions.rs`,
  `data/chips/R7KA8M2JF-pinfunctions.yaml`
- Modify: `ra-data-gen/src/{lib.rs,main.rs,extract.rs,generate.rs}`, `metapac-check/src/lib.rs`

**Interfaces:**
- Produces:
  - `ra-data-gen pinfunctions <manual-ch26.md>` parses the manual markdown (local only, never committed) into
    `data/chips/R7KA8M2JF-pinfunctions.yaml`: per pin, a list of `{ psel: u8, signal: String }`. Only peripheral rows
    are kept (PSEL ≠ 0); a cell listing several signals ("RXD0_B/SCL0_B/MISO0_B") becomes one entry per signal.
  - `generate` reads that YAML into `metadata::METADATA.pin_functions: &[PinFunction { pin: &str, psel: u8, signal: &str }]`.
  - Block `spi_v1` from SPI0_B, giving instances SPI0_B and SPI1_B (pac `SPI0_B`, `SPI1_B`; the singletons keep those
    names).

- [ ] **Step 1: Write the failing tests**

```rust
// ra-data-gen/tests/pinfunctions.rs (reads the committed YAML)
#[test] fn every_bga289_pin_has_a_table()        // every pin in the chip's BGA289 package appears in the YAML (an empty function list is allowed only for pins the manual lists without PSEL rows; the test names any missing pin)
#[test] fn spi_signals_are_psel_6()              // every signal matching ^(MOSI|MISO|RSPCK|SSL)[AB] has psel 6
#[test] fn known_entries()                       // P602 has (4, "MISO0_B"); P601 has (4, "SCK0_B") and (3, "GTIOC6A")
// metapac-check
#[test] fn metadata_pin_functions()             // METADATA.pin_functions contains { pin: "P602", psel: 4, signal: "MISO0_B" }; pac::SPI0_B.spcr().as_ptr() == 0x4035_C008
```

- [ ] **Step 2: Run them to see them fail**

Expected: compile or missing-file failures.

- [ ] **Step 3: Implement the parser, run it on the manual, and commit the YAML**

The manual's tables come from PDF conversion and vary in layout from port to port. When a port's table doesn't parse,
fix the parser rather than hand-editing the YAML. `every_bga289_pin_has_a_table` names any missing pin. The first
attempt found 144 of 208 pins.

- [ ] **Step 4: Add `spi_v1`; extract and generate; run the tests**

Expected: all `ra-data` tests pass; metapac-check passes; `embassy-ra` builds.

- [ ] **Step 5: Commit**

```bash
git -C ~/GitHub/ra-data commit -am "ra-data: pin-function table from the manual, spi block"
```

---

### Task 2: the SPI driver core and its divider math

**Files:**
- Create: `embassy-ra/src/spi.rs`
- Modify: `embassy-ra/{build.rs,src/lib.rs,Cargo.toml}` (`embedded-hal-async`)

**Interfaces:**
- Consumes: `metadata.pin_functions`; `gpio::set_peripheral_function`; `shared::modify_mstp`; `claim`.
- Produces:
  - `spi::Instance`: a sealed trait for `SPI0_B` and `SPI1_B`: registers, MSTPB bit, events, signal letter `A`/`B`.
  - Pin traits `SckPin<T>`, `MosiPin<T>`, `MisoPin<T>`, `CsPin<T>` (SSL0..3), each with `fn psel(&self) -> u8` and
    `fn group(&self) -> Option<char>`. They are generated by `build.rs` from `pin_functions` for signals
    `RSPCK{A,B}_x`, `MOSI{A,B}_x`, `MISO{A,B}_x` and `SSL{A,B}n_x`.
  - `spi::Config { frequency: Hertz, mode: embedded_hal::spi::Mode, bit_order: BitOrder, cs: Option<u8> /* SSLn driven by hardware, None = software CS */ }`.
  - `pub(crate) fn divider_for(tclk: Hertz, want: Hertz) -> (u8 /*SPBR*/, u8 /*BRDV*/, Hertz /*actual*/)`: the
    fastest rate ≤ `want`. If even 4096 can't get under it, use SPBR = 255 / BRDV = 3 and report that rate.
  - `Spi<'d, Blocking>::new_blocking(peri, sck, mosi, miso, config)`, plus `new_blocking_txonly` (no MISO) and
    `new_blocking_rxonly` (no MOSI).
  - `blocking_transfer`, `blocking_read`, `blocking_write`, `blocking_transfer_in_place`, generic over
    `W: Word` = `u8`, `u16`, `u32`.
  - `fn frequency(&self) -> Hertz`.
  - `#[doc(hidden)] pub fn __test_loopback(&mut self, on: bool)` behind `_test` (SPCR2.SPLP2).
  - Construction:
    - claims the instance and its pins;
    - checks all pins share one group, and panics naming the two if not;
    - routes the pins (PSEL 6, then PMR);
    - starts the module (MSTPB18/19);
    - sets BPEN = 1, MSTR = 1, SPMS = 0, SPFRF = 0, TXMD = 00;
    - sets SPCMD0 from `config` and the word size;
    - sets SPE at the start of each transfer.
  - Drop resets the pins (through `Flex`'s rules) and releases the claims.

- [ ] **Step 1: Write the failing host tests** (in `spi.rs`)

```rust
#[test] fn divider_exact()            // divider_for(125 MHz, 62.5 MHz) == (0, 0, 62.5 MHz); (125 MHz, 1 MHz) gives actual <= 1 MHz and the next faster setting would be > 1 MHz
#[test] fn divider_never_above()      // for want in [1 kHz, 7 MHz, 20 MHz, 33 MHz, 61 MHz]: actual <= want
#[test] fn divider_floor()            // divider_for(125 MHz, 1 kHz) == (255, 3, 125 MHz / 4096)
#[test] fn divider_follows_pclka()    // divider_for(62.5 MHz, 62.5 MHz).2 == 31.25 MHz
#[test] fn spcmd_word_and_mode()      // spcmd(Mode 3, MsbFirst, 16-bit word, brdv 1, cs Some(2)) == CPHA|CPOL|BRDV=1|SPB=0x0F|SSLA=2 as bits
```

- [ ] **Step 2: Run them to see them fail**

Expected: compile errors.

- [ ] **Step 3: Implement the pure parts (`divider_for`, `spcmd`) and run them**

Expected: pass.

- [ ] **Step 4: Commit**

```bash
git add embassy-ra && git commit -m "embassy-ra: spi config, divider and command encoding, pin traits from the pin-function table"
```

---

### Task 3: blocking transfers, proven in loopback

**Files:**
- Modify: `embassy-ra/src/spi.rs`
- Test: `tests/ra/src/bin/{spi_loopback,spi_modes,spi_rate,spi_pins}.rs`

**Interfaces:**
- Consumes: Task 2.
- Produces: working blocking transfers through the 4-stage FIFO (refill TX while draining RX; no overrun), and the
  `embedded-hal` 1.0 `SpiBus<u8|u16|u32>` impls (blocking).

- [ ] **Step 1: Write the failing hardware tests**

Every test uses SPI0_B with pins RSPCKA_B / MOSIA_B / MISOA_B (from the pin-function table) and loopback on, unless
it says otherwise.
- **`spi_loopback`:**
  - `blocking_transfer` of 1, 3, 4, 5, 300 bytes: received = sent;
  - `blocking_transfer` with read 10 and write 4: read[4..] == 0x00;
  - with read 4 and write 10: no error, and the first 4 match;
  - `blocking_transfer_in_place` of 64 bytes.
- **`spi_modes`:** for each of the 4 modes × MSB/LSB first × u8/u16/u32 words, a 32-word loopback round trip matches.
- **`spi_rate`:** at 1 MHz, 1000 bytes take 8.0 ms ± 5 % (DWT), and `frequency()` reports ≤ 1 MHz; at 31.25 MHz,
  `frequency()` == 31.25 MHz.
- **`spi_pins`:**
  - after `new_blocking`, the three pins' PmnPFS read PSEL 6, PMR 1;
  - after drop they read their reset value;
  - building with SCK from group _A and MOSI from group _B panics with both names. The test catches it with a
    `catch-panic`-free check: it calls `spi::check_groups(..)` (a `pub(crate)` fn exposed under `_test`) and asserts
    the `Err`.

- [ ] **Step 2: Run them to see them fail**

Expected: compile errors (no transfers).

- [ ] **Step 3: Implement the blocking transfers and `embedded-hal` impls**

- [ ] **Step 4: Run Task 3's tests and the earlier suites**

Expected: all `Test OK`.

- [ ] **Step 5: Commit**

```bash
git add embassy-ra tests && git commit -m "embassy-ra: blocking spi master transfers, embedded-hal spibus"
```

---

### Task 4: async DMA transfers

**Files:**
- Modify: `embassy-ra/src/spi.rs`, `embassy-ra/src/dma.rs` (if a helper is needed for register-paced transfers)
- Test: `tests/ra/src/bin/{spi_dma,spi_dma_cancel}.rs`

**Interfaces:**
- Consumes: `dma::Dma`, its event-paced `read`/`write`, and `Event`s SPIn_SPRI / SPIn_SPTI.
- Produces:
  - `Spi<'d, Async>::new(peri, sck, mosi, miso, tx_dma: Dma<'d>, rx_dma: Dma<'d>, config)`;
  - async `transfer`, `read`, `write`, `transfer_in_place`, generic over `W: Word`;
  - `embedded-hal-async` `SpiBus` impls.
  - TX is a DMA `write` paced by SPTI into SPDR; RX is a DMA `read` paced by SPRI from SPDR.
  - SPDCR2's trigger levels are set so each SPTI/SPRI means one free/filled stage (the implementer cites 43.2.8).
  - Completion is the RX transfer. For a write-only transfer, TX completion plus SPSR.CENDF.
  - Dropping a transfer stops both DMAs, clears SPE and resets the FIFOs (Review Focus 4).

- [ ] **Step 1: Write the failing hardware tests**

- **`spi_dma`:**
  - loopback `transfer` of 4096 bytes at 31.25 MHz: received = sent; takes ≤ 1.2 × 4096 × 8 / 31.25 MHz;
  - 1024 `u32` words;
  - `write` 1000 bytes, then `read` 1000 bytes (loopback of 0x00 fill: all zero).
- **`spi_dma_cancel`:**
  - a 65 535-byte transfer at 1 MHz dropped after 1 ms;
  - then both DMA channels report stopped and SPCR.SPE = 0;
  - a following 16-byte transfer is correct.

- [ ] **Step 2: Run them to see them fail**

Expected: compile errors.

- [ ] **Step 3: Implement the async transfers**

- [ ] **Step 4: Run every milestone 3b test and the earlier suites**

Expected: all `Test OK`.

- [ ] **Step 5: Update `embassy-ra/README.md`** (the SPI section, and the pin-function table), then commit

```bash
git add embassy-ra tests && git commit -m "embassy-ra: async dma spi transfers"
```

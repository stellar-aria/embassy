# embassy-ra milestone 4: SSIE (I²S/TDM) with DMA — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** An Embassy audio driver for the RA8M2's SSIE0: master-mode I²S and TDM, streaming continuously through DMA
ring buffers in both directions. The bit and frame clocks come from GPT channel 2 when the board has no audio
oscillator. It is proven on the EK-RA8M2 without wiring.

**Architecture:**
- **Audio clock:** with no AUDIO_CLK oscillator on the EK-RA8M2, the master clock is GTIOC2A, which SSIE takes
  internally (SSICR.CKS = 1, Fig 46.4). `ssie::AudioClock` runs GPT322 so that GTIOC2A toggles at a frequency
  computed from PCLKD. The SSIE bit-clock divider (CKDV) brings it to the bit clock. The sample rate is the closest
  this can give, and is reported.
- **DMA rings:** `dma.rs` gains repeat transfers (DMTMD.MD = 01, TKP = 1, 17.3.1.2). The channel cycles over a
  buffer of ≤ 1024 words forever, paced by an event; the position comes from DMSAR/DMDAR.
  `ssie::Ssie<'d>` uses one ring per direction, paced by SSI0_SSITXI / SSI0_SSIRXI.
  `write(&[u32]).await` / `read(&mut [u32]).await` copy into and out of the rings like embassy-stm32's ring-buffered
  SAI. A writer that falls behind (the DMA catches up with unwritten data) gets `Error::Underrun`; a reader that
  falls behind gets `Error::Overrun`.
- **Wiring-free proof** (Kate, 2026-12-01: no jumper for now):
  - the LR clock's rate is measured on its pin (PmnPFS.PIDR sampled against DWT);
  - transmit streams are timed against the sample rate;
  - receive streams read a pulled-up, unconnected RXD as all ones;
  - errors are provoked by starving the rings.
  - Loopback data integrity waits for the J1-17/J1-18 jumper or a codec.

**Tech Stack:** as milestone 3.

**Spec:** `docs/superpowers/specs/2026-12-01-embassy-ra-design.md`: v1 scope "Audio: SSIE (I²S and TDM) with DMA"; "the
EK-RA8M2 has no codec, so SSIE is tested as TX → RX loopback with a jumper". Kate (2026-12-01) chose no wiring for now,
so loopback is deferred. Milestone order item 4. Builds on branch `ra/m3-iic`.

## Global Constraints

- Everything from milestones 1–3 holds:
  - MIT OR Apache-2.0; never open `ra-hal` / `ra-metapac`; Secure only;
  - commit messages short and lowercase; never push;
  - cite manual sections;
  - no allocation, locks or blocking in interrupt handlers;
  - a final review whose findings are all fixed, Minors included.
- Branch `ra/m4-ssie` from `ra/m3-iic`; `ra-data` on its `main`.
- Manual: `~/Skyline/ra8m2_som/docs/reference/mcu/ra8m2-group-users-manual-hardware/`:
  - ch52 SSIE (section 46), ch23 DMAC (17), ch28 GPT (22);
  - ch26 I/O ports (20.6), ch20 ICU (Table 14.5), ch17 MSTP.
- **SSIE (SVD):**
  - SSIE0 at 0x4025_D000, SSIE1 at 0x4025_D100 (derived). Registers: SSICR 0x00, SSISR 0x04, SSIFCR 0x10,
    SSIFSR 0x14, SSIFTDR 0x18, SSIFRDR 0x1C, SSIOFR 0x20, SSISCR 0x24.
  - SSIE0 is full duplex (SSITXD0/SSIRXD0). SSIE1 is half duplex (SSIDATA1) and is out of scope.
- **SSICR (46.2.1):**
  - REN 0, TEN 1, MUEN 3, CKDV 7:4, DEL 8, PDTA 9, SDTA 10, SPDP 11, LRCKP 12, BCKP 13, MST 14;
  - SWL 18:16 (system word: 8/16/24/32/48/64/128/256), DWL 21:19 (data word: 8/16/18/20/22/24/32);
  - FRM 23:22 (frame word number, for TDM), IIEN 25, ROIEN 26, RUIEN 27, TOIEN 28, TUIEN 29, CKS 30 (1 = GTIOC2A).
  - The implementer copies the CKDV encoding (/1, /2, /4, /8, /16, /32, /64, /128, /6, /12, /24, /48, /96) and the
    SWL/DWL/FRM rules from 46.2.1 and its tables.
- **Formats (46.3):**
  - I²S (46.3.1): 2 system words per frame, DEL = 1;
  - TDM (46.3.3): 2 × (FRM + 1) words per frame (4, 6 or 8 channels), with SSIOFR selecting TDM.
  - The implementer copies the exact SSIOFR fields (46.2.7).
- **FIFO (46.2.3–4):** 32 stages of 4 bytes each way. SSIFCR: TFRST/RFRST resets, AUCKE (audio clock enable), and the
  TTRG/RTRG trigger levels that set when SSITXI/SSIRXI fire. The implementer cites the field positions.
- **Status (46.2.2):** SSISR idle flags; overflow/underflow flags for TX/RX (TUIRQ, TOIRQ, RUIRQ, ROIRQ), cleared as
  46.2.2 says.
- **Procedures:**
  - start 46.6.1, halt 46.6.5, error handling 46.6.6, resume 46.6.7;
  - software reset 46.8.1;
  - master-mode notes 46.9.2 (AUCKE before MST communication; LRCONT; BCKASTP).
- **Events (Table 14.5):** SSI0_SSITXI 0x0B3, SSI0_SSIRXI 0x0B4, SSI0_SSIF 0x0B6 (errors/idle).
- **Module stop:** MSTPCRC.MSTPC8 (SSIE0) (11.2). GPT322 is the GPT block's own MSTP bit, as the time driver uses for
  GPT320/321.
- **Pins (pin-function YAML, PSEL 18 = 0b10010):**
  - group B: SSIBCK0_B P112, SSIFS0_B/SSILRCK0 P113, SSIRXD0_B P114, SSITXD0_B P115. These are on the EK's
    unpopulated header J1: P115/P114 are J1-17/J1-18, the future jumper.
  - group A: P403–P406. On the EK, P405/P406 are driven by the Ethernet PHY (RGMII RX_CTL, RXD3), so the tests use
    group B.
  - AUDIO_CLK (P400) is not used.
- **GPT audio clock (22.2):**
  - GPT322 (0x4032_2200) counts PCLKD (250 MHz under `pll_1ghz`), saw-wave up-counting, period GTPR + 1.
  - GTIOR.GTIOA = toggle at cycle end with initial low. The implementer confirms the encoding in Tables 22.4/22.5;
    expected 0b01100.
  - OAE = 1, so GTIOC2A = PCLKD / (2 × (GTPR + 1)), 50 % duty.
  - No pin is routed: SSIE takes GTIOC2A internally. If the hardware needs the GPT output enabled for that, OAE covers
    it; a pin is still not routed.
- **DMAC repeat mode (17.3.1.2, 17.2.10):**
  - MD = 01, DTS = repeat area (destination for RX, source for TX), TKP = 1 (never stops);
  - DMCRA = repeat size (≤ 1024, DMCRAH = DMCRAL); DMCRB = any non-zero count, since TKP keeps it going;
  - DMINT.RPTIE = 1: an interrupt at each wrap.

## Review Focus

1. **A writer that stops feeding the ring, then resumes:** `write` returns `Err(Error::Underrun)` once the DMA has
   sent data that was never written, not stale samples presented as success. The next `write` restarts cleanly: ring
   refilled, stream resynchronised, no second error. Pinned in Task 4 (`ssie_errors`).
2. **A sample rate the GPT and CKDV can't hit exactly** (48 kHz from 250 MHz):
   - `AudioClock` picks the closest achievable rate;
   - `Ssie::sample_rate()` reports it;
   - the measured LR clock matches the reported rate within 0.5 %, not the requested one;
   - a rate below the clock's reach panics, naming it.
   - Pinned in Task 1 (`audio_clock_*`) and Task 3 (`ssie_clocks`).
3. **Dropping the `Ssie` (or a `read`/`write` future) mid-stream:**
   - both DMA channels stop, SSIE is halted by its procedure (46.6.5, idle reached), and the GPT clock stops;
   - a new `Ssie` streams correctly.
   - Pinned in Task 4 (`ssie_stream`).
4. **D-cache on with the ring buffers in cached SRAM:**
   - TX data reaches the DMA (cleaned per write);
   - RX data is read fresh (invalidated per read, with line-safe edges, as for SPI);
   - the all-ones RX check passes with the D-cache on.
   - Pinned in Task 4 (`ssie_stream`, a D-cache pass).
5. **Data word sizes and TDM channel counts that SWL/DWL/FRM forbid** (e.g. 32-bit data in a 16-bit system word, 6
   channels with a 256-bit frame): `Config` validation rejects them with a panic naming the rule (46.2.1 tables),
   not undefined hardware behaviour. Pinned in Task 2 (host tests `config_*`).

---

## File Structure

| File | Responsibility |
|---|---|
| `embassy-ra/src/ssie.rs` | `Ssie`, `Config`, formats, pin traits, the audio clock maths, SSICR encoding, streaming |
| `embassy-ra/src/ssie/clock.rs` (or inside `ssie.rs`) | `AudioClock` on GPT322 |
| `embassy-ra/src/dma.rs` | repeat-mode ring transfers |
| `embassy-ra/build.rs` | SSIE pin traits from PSEL 18 `SSI*0_x` entries |
| `tests/ra/src/bin/{ssie_clocks,ssie_stream,ssie_errors,ssie_pins}.rs` | hardware tests |

---

### Task 1: the audio clock

**Files:**
- Create: `embassy-ra/src/ssie.rs` (the clock part)
- Modify: `embassy-ra/src/lib.rs`

**Interfaces:**
- Produces:
  - `pub(crate) struct ClockPlan { gtpr: u32, ckdv: u8 /*SSICR.CKDV code*/, actual_fs: Hertz }` and
    `pub(crate) fn clock_plan(pclkd: Hertz, fs: Hertz, bits_per_frame: u32) -> Result<ClockPlan, Hertz>`:
    - BCK = fs × bits_per_frame, MCK = PCLKD / (2 × (GTPR + 1));
    - over every CKDV ratio and the GTPR values it implies, the plan whose fs is closest to the request (ties to the
      smaller GTPR);
    - `Err(fs)` if even the slowest setting can't reach it.
  - `pub struct AudioClock<'d>` from `AudioClock::new(gpt: Peri<'d, GPT322>, plan)` (pub(crate) use by `Ssie`):
    - starts GPT322 toggling GTIOC2A;
    - `Drop` stops it and sets its MSTP bit.

- [ ] **Step 1: Write the failing host tests**

```rust
#[test] fn audio_clock_48k()        // clock_plan(250 MHz, 48 kHz, 64): |actual − 48 kHz| / 48 kHz < 1 %; actual matches PCLKD / (2(GTPR+1)) / CKDV / 64 exactly (integer maths)
#[test] fn audio_clock_44k1()       // 44.1 kHz, 64 bits/frame: < 1 % error; reports actual
#[test] fn audio_clock_tdm8()       // 48 kHz, 256 bits/frame (8 × 32): BCK 12.288 MHz target; actual within 2 %
#[test] fn audio_clock_closest()    // for fs in [8k, 16k, 32k, 96k]: no other (GTPR, CKDV) pair is closer (brute force over all)
#[test] fn audio_clock_unreachable()// clock_plan(250 MHz, 10 Hz, 64) → Err(10 Hz)
```

- [ ] **Step 2: Run them to see them fail**

Expected: compile errors.

- [ ] **Step 3: Implement `clock_plan` and `AudioClock`**

- [ ] **Step 4: Run the host tests and the target build**

Expected: pass.

- [ ] **Step 5: Commit**

```bash
git add embassy-ra && git commit -m "embassy-ra: ssie audio clock from gpt322"
```

---

### Task 2: SSIE configuration, pins and the SSICR encoding

**Files:**
- Modify: `embassy-ra/{src/ssie.rs,build.rs}`

**Interfaces:**
- Produces:
  - `pub enum Format { I2s, Tdm { channels: u8 /*4, 6 or 8*/ } }`;
  - `pub enum DataBits { B16, B24, B32 }`, with the system word as large as the data (16 → 16, 24 → 32, 32 → 32).
  - `pub struct Config { pub format: Format, pub data_bits: DataBits, pub sample_rate: Hertz /* default 48 kHz */, pub rx_pullup: bool }`,
    `#[non_exhaustive]`, with `Default` (I²S, 32-bit, 48 kHz).
  - `pub(crate) fn ssicr(config: &Config, ckdv: u8) -> Result<u32, &'static str>`: MST, CKS = 1, the formats' DEL,
    SWL/DWL/FRM, and BCKP/LRCKP for I²S timing (46.3.1). Combinations the tables forbid return `Err` naming the rule.
  - `pub(crate) fn ssiofr(config: &Config) -> u32`.
  - `bits_per_frame(config) -> u32` (I²S: 2 × system word; TDM: channels × system word).
  - Pin traits `BckPin<T>`, `LrckPin<T>` (SSILRCK0/SSIFS0), `TxdPin<T>`, `RxdPin<T>` with `psel()`/`group()`,
    generated from PSEL 18 entries (`SSIBCK0_x`, `SSIFS0_x` / `SSILRCK0`, `SSITXD0_x`, `SSIRXD0_x`); SSIE0 only.
  - Pins of one SSIE must share a group (20.6), checked by `gpio::check_groups`.

- [ ] **Step 1: Write the failing host tests**

```rust
#[test] fn ssicr_i2s_32()         // default config, ckdv 2: MST|CKS|DEL, SWL = 32 (0b011), DWL = 32 (0b110), CKDV field = 2
#[test] fn ssicr_i2s_16()         // B16: SWL 16, DWL 16
#[test] fn ssicr_tdm8()           // Tdm{8}, B32: FRM per 46.2.1 for 8 channels; bits_per_frame == 256
#[test] fn config_rejects()       // Tdm{5} and Tdm{3} → Err naming the channel rule; Tdm{8} with B24 → Ok (32-bit system words)
#[test] fn bits_per_frame()       // I2s B16 → 32, I2s B24 → 64, Tdm{4} B32 → 128
```

- [ ] **Step 2: Run them to see them fail**

Expected: compile errors.

- [ ] **Step 3: Implement the encodings and the pin-trait generation**

- [ ] **Step 4: Run the host tests and the target build**

Expected: pass, and impls generated for P112–P115 (group B) and P403–P406 (group A).

- [ ] **Step 5: Commit**

```bash
git add embassy-ra && git commit -m "embassy-ra: ssie config, ssicr encoding, pin traits"
```

---

### Task 3: DMA rings and starting the SSIE

**Files:**
- Modify: `embassy-ra/src/{dma.rs,ssie.rs}`
- Test: `tests/ra/src/bin/{ssie_clocks,ssie_pins}.rs`

**Interfaces:**
- Consumes: Tasks 1–2; `dma::Dma`.
- Produces:
  - `pub(crate) struct Ring<'a, W: Word>` in `dma.rs`, from
    `Dma::ring_from(&mut self, request, src: *const W /*register*/, buf: &'a mut [W])` (RX: register → ring) and
    `Dma::ring_to(&mut self, request, buf, dst: *mut W)` (TX: ring → register).
    - Repeat mode, TKP = 1, `buf.len()` ≤ 1024.
    - `fn position(&self) -> usize` (the next index the DMA uses, from DMDAR/DMSAR minus the buffer's bus address).
    - `fn wraps(&self) -> u32` (repeat-end interrupts counted by the DMA handler, with a waker per channel).
    - `Drop` stops the channel.
  - `pub(crate) fn ring_distance(writer: u64, reader: u64, len: usize) -> Result<usize, Overflow>`: the ring
    bookkeeping (a 64-bit sample count per side, extended across wraps with `wraps()`), host-tested.
  - `Ssie::new(peri: Peri<'d, SSIE0>, gpt: Peri<'d, GPT322>, bck, lrck, txd, rxd, tx_dma: Dma<'d>, rx_dma: Dma<'d>, tx_buf: &'d mut [u32], rx_buf: &'d mut [u32], config) -> Self`:
    - claims the instance and pins (RXD with the pull-up if `config.rx_pullup`);
    - plans and starts the audio clock;
    - resets the FIFOs, sets SSIFCR (AUCKE and trigger levels), SSICR and SSIOFR;
    - zero-fills the TX ring and starts both rings;
    - enables TEN and REN per 46.6.1.
  - `fn sample_rate(&self) -> Hertz`.
  - `__test_ssisr()` (`_test`) to read the status.

- [ ] **Step 1: Write the failing hardware tests**

- **`ssie_clocks`:**
  - `Ssie::new` with I²S 32-bit 48 kHz on group B;
  - measure LRCK (P113, PIDR via the pac) for 20 ms with DWT: its frequency is within 0.5 % of `sample_rate()`,
    which is within 1 % of 48 kHz;
  - the same for 16-bit data and for TDM 8 (LRCK/FS = sample rate, one pulse per frame);
  - after 50 ms of streaming silence, SSISR shows no underflow (the TX ring keeps the FIFO fed).
- **`ssie_pins`:**
  - P112–P115 read PSEL 0b10010, PMR 1 while held (P114 PCR 1 with `rx_pullup`);
  - after drop: their reset values, the SSIE0 and GPT322 MSTP bits set, and both DMA channels stopped;
  - `__test_check_groups` refuses SSIBCK0_A with SSITXD0_B.

- [ ] **Step 2: Run them to see them fail**

Expected: compile errors.

- [ ] **Step 3: Implement the rings and the start sequence**

- [ ] **Step 4: Run Task 3's tests and the DMA tests** (`dma.rs` changed: `dma_memcpy`, `dma_event`, `dma_cancel`,
  `dma_chunk_events`, `spi_dma`)

Expected: all `Test OK`.

- [ ] **Step 5: Commit**

```bash
git add embassy-ra tests && git commit -m "embassy-ra: dma repeat rings, ssie master start on the gpt audio clock"
```

---

### Task 4: streaming, errors and teardown

**Files:**
- Modify: `embassy-ra/src/ssie.rs`
- Test: `tests/ra/src/bin/{ssie_stream,ssie_errors}.rs`

**Interfaces:**
- Consumes: Task 3.
- Produces:
  - `async fn write(&mut self, samples: &[u32]) -> Result<(), Error>`: waits for room (the ring wrap interrupts), then
    copies, cleaning the D-cache for what it wrote. `Err(Underrun)` if the DMA passed the write position since the
    last call.
  - `async fn read(&mut self, samples: &mut [u32]) -> Result<(), Error>`: waits for data, then copies, invalidating
    the D-cache first (whole lines inside the ring; the rings are 32-byte aligned and sized, else `new` panics).
    `Err(Overrun)` if the DMA lapped the reader.
  - `pub enum Error { Underrun, Overrun }`.
  - After an error, the next call resynchronises: TX refilled with zeros ahead of the DMA, RX reader jumped to the DMA
    position.
  - Hardware FIFO errors (SSISR TUIRQ/ROIRQ, which shouldn't happen while the rings run) are cleared by 46.6.6 and
    reported the same way.
  - Drop:
    - halt per 46.6.5 (TEN = REN = 0, wait for idle, bounded);
    - stop both rings, reset the FIFOs, stop the audio clock, set MSTPC8, release the pins and claim.

- [ ] **Step 1: Write the failing hardware tests**

- **`ssie_stream`:**
  - I²S 32-bit 48 kHz, rings of 512 words;
  - write a ramp continuously for 200 ms of samples in 64-word chunks: no error, and the elapsed time (DWT) matches
    samples / (2 × sample_rate) within 1 %;
  - meanwhile `read` the same amount: no error, every word 0xFFFF_FFFF (RXD pulled up, unconnected);
  - drop the `Ssie` mid-stream (a `write` future dropped too); then a new `Ssie` streams 50 ms without error;
  - the same stream with the D-cache on, rings in SRAM.
- **`ssie_errors`:**
  - stream, then wait 20 ms without writing: the next `write` → `Err(Underrun)`, and the one after `Ok` with the
    stream continuing (no second error over 50 ms);
  - stream, then 20 ms without reading: `read` → `Err(Overrun)`, then `Ok`.

- [ ] **Step 2: Run them to see them fail**

Expected: compile errors.

- [ ] **Step 3: Implement streaming, the error paths and Drop**

- [ ] **Step 4: Run every SSIE test, then the full suite** (end of plan)

Expected: all `Test OK`.

- [ ] **Step 5: Update `embassy-ra/README.md` (the SSIE section; loopback waits for the J1-17/18 jumper) and commit**

```bash
git add embassy-ra tests && git commit -m "embassy-ra: ssie streaming through dma rings, underrun and overrun"
```

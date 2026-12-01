# embassy-ra milestone 3a: DMAC and DTC — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Async DMA on the RA8M2's DMAC (memory copies and event-paced peripheral transfers) and an event-driven DTC
transfer, on either core, each proven on the EK-RA8M2 without external wiring.

**Architecture:**
- **Per core:** DMAC0 and DTC0 serve CPU0, DMAC1 and DTC1 serve CPU1, at the same addresses (like the ICU). Each image
  drives its own core's DMAC and DTC, and DMA channel claims become per core.
- **DMAC:** a channel driver `dma::Dma` per channel singleton (`DMAC00`..`DMAC07`) with a bound completion interrupt
  (`DMACcn_INT`). DMAC1's channels are reached through the same singletons on the M33.
- **DTC:** a driver whose transfers are attached to an IEL slot: the slot's event starts the DTC (IELSRn.DTCE), and the
  CPU interrupt after the last transfer completes the future.
- **Tests without wiring:**
  - DMAC: memory-to-memory copies, and a GPT timer's overflow event pacing a DMA read.
  - DTC: the ELC software event.

**Tech Stack:** as milestones 1–2.

**Spec:** `docs/superpowers/specs/2026-12-01-embassy-ra-design.md`: version 1 scope "Data: DMAC and DTC", the runtime
claim ("the same rule hands out each core's ICU/IELSR event slots and DMA channels"), and milestone 3. This is the
first of four milestone 3 plans (DMA, then SPI, ADC, IIC). Builds on branch `ra/m2`.

## Global Constraints

- Everything from milestones 1–2 holds:
  - MIT OR Apache-2.0; never open `ra-hal` / `ra-metapac`; Secure only;
  - commit messages short and lowercase; never push;
  - cite the manual section for every register value;
  - no allocation, locks or blocking in interrupt handlers.
- Branch `ra/m3-dma` from `ra/m2`. `ra-data` changes are committed on `ra-data`'s `main`.
- Manual (`~/Skyline/ra8m2_som/docs/reference/mcu/ra8m2-group-users-manual-hardware/`): ch23 DMAC (section 17),
  ch24 DTC (18), ch25 ELC (19), ch20 ICU (14), ch17 MSTP (11).
- **Addresses (SVD):** DMAC00 0x4000_A000, channels 0x40 apart (DMAC07 0x4000_A1C0); DMA0 (common: DMAST, DMCTL,
  DMECHR) 0x4000_A800; DTC0 0x4000_AC00; ELC 0x4020_1000. Per-core aliasing: "DMAC0 is dedicated to CPU0 and can
  only be accessed from CPU0" (17.2), the same for DTC.
- **Channel registers (SVD offsets):** DMSAR 0x00, DMDAR 0x04, DMCRA 0x08, DMCRB 0x0C, DMTMD 0x10 (16-bit), DMINT 0x13,
  DMAMD 0x14 (16-bit), DMOFR 0x18, DMCNT 0x1C (DTE bit 0), DMREQ 0x1D (SWREQ bit 0, CLRS bit 4), DMSTS 0x1E (DTIF bit 4,
  ACT bit 7). DMA0.DMAST bit 0 = DMST (module operation enable).
- **Events (Table 14.5):** DMAC channel n's interrupt on core c is `0x040 + 8 × c + n` (DMAC00_INT 0x040 … DMAC17_INT
  0x04F). ELC software event 0 is `ELC_SWEVT0` 0x0CC. GPT322's overflow event comes from Table 14.5 (GPT2_OVF), which
  the implementer looks up and cites.
- **Activation:**
  - A channel's peripheral trigger is this core's ICU `DELSRn` (n = channel), field DELS[9:0] = the event (14.2).
  - Software start: DMREQ.SWREQ, with CLRS = 1 so the request stays set and a normal-mode transfer runs to the end
    (17.2.15).
- **Module stop (11.2):** MSTPCRA.MSTPA22 = DMAC0 + DTC0, MSTPA23 = DMAC1 + DTC1, MSTPCRC.MSTPC14 = ELC. Clear them
  through `shared::modify_mstp`.
- **DTC (18.2–18.3):**
  - Vector number = the IEL slot n; the vector table entry is at DTCVBR_SEC + 4 × n; DTCVBR_SEC is 1 KB aligned.
  - Transfer information is 16-byte aligned, 16 bytes: byte 0x01 MRC, 0x02 MRB, 0x03 MRA, word 0x04 SAR, word 0x08 DAR,
    halfword 0x0C CRB, halfword 0x0E CRA.
  - DTCST bit 0 starts the module. IELSRn.DTCE (bit 24) routes the slot's event to the DTC.
- **ELC software event (19.2.2):** ELCR.ELCON (bit 7) = 1, then ELSEGRn writes: WE (bit 6) = 1 with WI (bit 7) = 0, then
  SEG (bit 0) = 1 with WE = 1, then WI = 1 to lock. The implementer checks this order against 19.2.2 / 19.3 and
  ledgers any difference.
- **D-cache:** the M85 may run with its D-cache on. DMA and DTC read and write SRAM directly. Before a transfer the HAL
  cleans the source range; after it, it invalidates the destination range. Partial cache lines at the destination's
  edges are cleaned and invalidated, never invalidated alone.

## Review Focus

1. **A transfer future dropped before completion** (a `select`/`with_timeout` loses): the channel is stopped
   (DMCNT.DTE = 0, ACT clear) before the borrow of the buffer ends, and a later transfer on the channel works. Pinned in
   Task 2 (`dma_cancel`).
2. **Copies longer than one transfer count** (> 65 535 units) and **zero-length** copies: the long one is split and
   completes exactly; zero-length returns at once without starting the channel. Pinned in Task 2 (`dma_memcpy`).
3. **DMA with the M85 D-cache on:** the copy sees what the CPU just wrote, and the CPU sees what the DMA wrote, with a
   destination that doesn't start or end on a cache line and with bytes next to it that must survive. Pinned in Task 2
   (`dma_memcpy_dcache`).
4. **Both cores using "channel 0" at once:** independent DMACs, no claim conflict, both copies correct. Pinned in Task 2
   (`dual_dma`).
5. **A DTC transfer whose slot is also enabled in the NVIC:** the DTC runs on each event, and the CPU interrupt fires
   only after the last transfer (DISEL = 0), when the future completes. Pinned in Task 3 (`dtc_swevt`).

---

## File Structure

| File | Responsibility |
|---|---|
| `~/GitHub/ra-data/ra-data-gen/src/extract.rs`, `data/registers/{dmac,dma,dtc,elc}_v1.yaml`, `metapac-check/src/lib.rs` | extract the four blocks; address checks |
| `embassy-ra/build.rs` | DMA0 and ELC are HAL-owned (no singleton); DMAC00–07 and DTC0 are singletons (DTC0 for `Dtc::new`) |
| `embassy-ra/src/claim.rs` | `DmaChannel` claims per core (like `Iel`) |
| `embassy-ra/src/dma.rs` | `Word`, `Channel`, `Dma`, `InterruptHandler`, cache maintenance helpers |
| `embassy-ra/src/elc.rs` | `elc::software_event(n)` |
| `embassy-ra/src/dtc.rs` | `Dtc`, `TransferInfo`, `Transfer`, `InterruptHandler` |
| `tests/ra/src/bin/{dma_memcpy,dma_memcpy_dcache,dma_event,dma_cancel,dtc_swevt}.rs`, `tests/ra{,-m33}/src/bin/dual_dma.rs` | hardware tests |

---

### Task 1: register data for DMAC, DMA, DTC and ELC

**Files:**
- Modify: `~/GitHub/ra-data/ra-data-gen/src/extract.rs` (`BLOCKS`), `ra-data-gen/tests/sysc.rs`, `metapac-check/src/lib.rs`;
  regenerate `data/registers/`
- Modify: `embassy-ra/build.rs` (`HAL_OWNED`)

**Interfaces:**
- Produces:
  - Blocks `dmac_v1` (from DMAC00), `dma_v1` (DMA0), `dtc_v1` (DTC0), `elc_v1` (ELC).
  - In the metapac: `pac::DMAC00`..`DMAC07`, `pac::DMA0`, `pac::DTC0`, `pac::ELC` and their `_NS` aliases.
  - In embassy-ra: singletons `DMAC00`..`DMAC07` and `DTC0`.

- [ ] **Step 1: Write the failing checks**

`metapac-check/src/lib.rs`:

```rust
#[test] fn dmac_channels()   // pac::DMAC00.dmsar().as_ptr() == 0x4000_A000; pac::DMAC07.dmcnt().as_ptr() == 0x4000_A1DC
#[test] fn dma_dtc_elc()     // pac::DMA0.dmast().as_ptr() == 0x4000_A800; pac::DTC0.dtcvbr_sec().as_ptr() == 0x4000_AC14; pac::ELC.elcr().as_ptr() == 0x4020_1000
```

`ra-data-gen/tests/sysc.rs`:

```rust
#[test] fn dmac_derived_channels_share_a_block()   // instances DMAC00..DMAC07 → "dmac_v1"; DMA0 → "dma_v1"; DTC0 → "dtc_v1"
```

- [ ] **Step 2: Run them to see them fail**

Run: `cargo test -p ra-data-gen` and `cargo test --manifest-path metapac-check/Cargo.toml` in `~/GitHub/ra-data`.
Expected: the instance test fails (no block); metapac-check fails to compile (`DMAC00` is a `*mut ()`).

- [ ] **Step 3: Add the four blocks to `BLOCKS`, extract, generate**

Add transforms only if extraction fails or names collide, each with a reason, as in milestone 1.

- [ ] **Step 4: Run them to see them pass; build embassy-ra**

Expected:
- the ra-data tests pass (10 in sysc.rs);
- metapac-check passes (7);
- `embassy-ra` builds for both time-driver features;
- the milestone 1 and 2 hardware suites still pass (a new peripheral changes `PERIPHERAL_COUNT` and `LAYOUT_HASH`;
  both images rebuild).

- [ ] **Step 5: Commit**

```bash
git -C ~/GitHub/ra-data commit -am "ra-data: dmac, dma, dtc and elc blocks"
git add embassy-ra && git commit -m "embassy-ra: dmac, dtc singletons from the new metapac blocks"
```

---

### Task 2: the DMAC driver

**Files:**
- Create: `embassy-ra/src/dma.rs`
- Modify: `embassy-ra/src/{claim.rs,lib.rs}`, `embassy-ra/README.md`
- Test: host tests in `claim.rs` and `dma.rs`;
  `tests/ra/src/bin/{dma_memcpy,dma_memcpy_dcache,dma_event,dma_cancel}.rs`, `tests/ra{,-m33}/src/bin/dual_dma.rs`

**Interfaces:**
- Consumes: `icu::bind`, `claim::try_claim`, `shared::modify_mstp`, `cpu::Core`, `bind_interrupts!`.
- Produces:
  - `claim::Resource::DmaChannel(u8)` is per core (stored like `Iel`, one bitmap per core).
  - `dma::Word`: a sealed trait for `u8`, `u16`, `u32`, with `const SIZE: u8` (DMTMD.SZ: 0, 1, 2).
  - `dma::Channel`: a sealed trait over the singletons `DMAC00`..`DMAC07` with `fn number(&self) -> u8`, plus
    `dma::AnyChannel`.
  - `dma::InterruptHandler`: clears DMSTS.DTIF, wakes the channel's waker, clears the slot's IR. One handler type
    serves every channel; the handler finds its channel from the slot through a per-core `[AtomicU8; 96]` map written
    by `Dma::new`.
  - `dma::Dma<'d>`:
    - `Dma::new<I: Interrupt>(ch: Peri<'d, impl Channel>, irq: impl Binding<I, InterruptHandler> + 'd) -> Self`:
      claims `DmaChannel(n)`, starts the module (MSTPA22 on CPU0, MSTPA23 on CPU1; DMAST.DMST = 1), and binds event
      `0x040 + 8 × core + n` to `I`'s slot;
    - `async fn memcpy<W: Word>(&mut self, src: &[W], dst: &mut [W])`: panics if the lengths differ; zero length
      returns at once; longer than 65 535 units, it goes in chunks;
    - `unsafe async fn read<W: Word>(&mut self, request: Event, src: *const W, dst: &mut [W])`: a fixed source, the
      destination incrementing, one unit per event;
    - `unsafe async fn write<W: Word>(&mut self, request: Event, src: &[W], dst: *mut W)`: the mirror of `read`.

    `read` and `write` are `unsafe` because the raw pointer must be a valid peripheral register for the whole transfer.
    Event-paced transfers set this core's `DELSRn` (n = channel) to `request`, and clear it at the end.
  - Every transfer future stops the channel when dropped: DTE = 0, wait for ACT = 0, clear DELSRn.
  - `pub(crate) fn dcache_clean(ptr, len)` and `dcache_invalidate_preserving(ptr, len)` in `dma.rs`, no-ops when the
    D-cache is off. The second cleans and invalidates partial edge lines, and only invalidates whole lines inside.

- [ ] **Step 1: Write the failing host tests**

```rust
// claim.rs
#[test] fn dma_channels_are_per_core()   // DmaChannel(3) Cpu0 ok, DmaChannel(3) Cpu1 ok, DmaChannel(3) Cpu0 again Err(owner Cpu0)
// (replaces dma_channels_are_shared; every_resource_round_trips skips the cross-core check for DmaChannel as for Iel)
// dma.rs
#[test] fn chunking()                    // chunks(100_000) yields [65_535, 34_465]; chunks(0) yields nothing; chunks(65_535) yields [65_535]
#[test] fn edge_lines()                  // edge_lines(0x2000_0010, 0x40) with 32-byte lines == (Some(0x2000_0000), Some(0x2000_0040)), whole lines 0x2000_0020..0x2000_0040
```

- [ ] **Step 2: Run them to see them fail**

Expected: compile errors (`chunks`, `edge_lines` not found), and `dma_channels_are_per_core` fails.

- [ ] **Step 3: Make DMA claims per core; implement `chunks` and `edge_lines` (pure); run the host tests**

Expected: all host tests pass (20 − 1 + 3 = 22).

- [ ] **Step 4: Write the failing hardware tests**

Every test binds `IEL8 => dma::InterruptHandler` and uses `Dma::new(p.DMAC00, Irqs)` unless it says otherwise.

- **`dma_memcpy`:**
  - copies 4096 `u8`, 1024 `u32`, 3 `u16` (odd count) and 100 000 `u8` (two chunks) from patterned sources;
  - asserts each destination equals its source;
  - a zero-length copy returns without touching DMCNT;
  - logs the 4096-byte copy time with DWT.
- **`dma_memcpy_dcache`:**
  - D-cache on;
  - source written just before the copy;
  - destination a 100-byte window at offset 7 inside a 256-byte buffer whose other bytes are set to 0xA5;
  - after the copy, the window holds the source and every other byte is still 0xA5.
- **`dma_event`:**
  - GPT322 running free with a 1 µs period (TPCS /1 at 250 MHz, GTPR = 249), module started through `modify_mstp`;
  - `read(GPT2_OVF, GTCNT of GPT322, &mut buf[..16])`;
  - every sample is < 250 (taken just after an overflow);
  - the 16 transfers took 16 ± 2 µs.
- **`dma_cancel`:**
  - starts a `read` paced by an event that never fires (GPT323's overflow, with the timer stopped);
  - `with_timeout(1 ms)` drops it;
  - then asserts DMCNT.DTE = 0, DMSTS.ACT = 0 and this core's DELSR0 = 0;
  - then a `memcpy` on the same channel works.
- **`dual_dma`:** each core:
  - takes its own `DMAC00` (both claims succeed);
  - copies 64 KB at the same moment (start synchronized through the mailbox);
  - checks its own result.

  The M33 reports through the mailbox.

- [ ] **Step 5: Run them to see them fail**

Expected: compile errors (`dma` not found).

- [ ] **Step 6: Implement `dma.rs`**

Configuration:
- **memcpy:** normal transfer mode (DMTMD.MD = 00); source and destination incrementing (DMAMD.SM = DM = 10b);
  DMINT.DTIE = 1; software start (DMREQ = SWREQ | CLRS).
- **read/write:** normal mode, one side fixed (SM or DM = 00b); DELSRn = the event; DTE = 1.

Completion is the transfer-end interrupt (DMSTS.DTIF). Cache maintenance runs before and after on the M85.

- [ ] **Step 7: Run all of Task 2's tests, then the milestone 1 and 2 suites**

Expected: `Test OK` for each; nothing regressed.

- [ ] **Step 8: Commit**

```bash
git add embassy-ra tests
git commit -m "embassy-ra: dmac channels, async memcpy and event-paced transfers, per-core dma claims"
```

---

### Task 3: ELC software events and the DTC

**Files:**
- Create: `embassy-ra/src/{elc.rs,dtc.rs}`
- Modify: `embassy-ra/src/{lib.rs,icu.rs}`, `embassy-ra/README.md`
- Test: `tests/ra/src/bin/dtc_swevt.rs`

**Interfaces:**
- Consumes: `icu::try_bind` (to which Task 3 adds a DTC flag), `shared::modify_mstp`, the D-cache helpers from Task 2.
- Produces:
  - `elc::software_event(n: u8)`, n 0–3: starts the ELC module and ELCR.ELCON once, then runs the ELSEGRn write
    sequence. Events: `icu::Event::ELC_SWEVT0` (0x0CC) and `ELC_SWEVT1` (0x0CD).
  - `icu::bind_dtc(slot: Iel, event: Event)`: like `bind`, and also sets IELSRn.DTCE (bit 24).
  - `dtc::TransferInfo`: `#[repr(C, align(16))]`, 16 bytes, laid out as in Global Constraints, built by
    `TransferInfo::normal::<W: Word>(src: *const W, dst: *mut W, count: u16, src_inc: bool, dst_inc: bool) -> Self`.
  - `dtc::Dtc<'d>`:
    - `Dtc::new(p: Peri<'d, peripherals::DTC0>) -> Self`: starts the module (MSTPA22/23 per core); points DTCVBR_SEC at a
      static, 1 KB-aligned `[AtomicU32; 96]` vector table (one per image, so per core); sets DTCST = 1.
    - `unsafe async fn run<I: Interrupt>(&mut self, irq: impl Binding<I, InterruptHandler>, event: Event, info: Pin<&mut TransferInfo>)`:
      writes the vector entry for `I`'s slot, calls `bind_dtc`, unmasks the slot, and awaits the CPU interrupt the DTC
      raises after the last transfer (DISEL = 0). `unsafe` because `info`'s addresses are raw.
  - `dtc::InterruptHandler`: clears the slot's IR and wakes the slot's waker. The DTC has already cleared DTCE.
  - Dropping `run` early clears DTCE and IELSRn and the vector entry.

- [ ] **Step 1: Write the failing hardware test `dtc_swevt`**

Run the DTC with `TransferInfo::normal::<u32>(src.as_ptr(), dst.as_mut_ptr(), 8, true, true)` on `IEL9` with
`ELC_SWEVT0`. A second task fires `elc::software_event(0)` 8 times, 100 µs apart. Assert:
- after 7 events, `run` hasn't completed and `dst[..7] == src[..7]`;
- after the 8th it completes within 1 ms and `dst == src`;
- IELSR9.DTCE = 0 afterwards.

- [ ] **Step 2: Run it to see it fail**

Expected: compile error (`dtc`/`elc` not found).

- [ ] **Step 3: Implement `elc.rs`, `icu::bind_dtc`, and `dtc.rs`**

- [ ] **Step 4: Run `dtc_swevt`, then every milestone 3a test and the milestone 1–2 suites**

Expected: all `Test OK`.

- [ ] **Step 5: Update `embassy-ra/README.md`**

Cover:
- DMA: per-core DMACs, binding a slot, memcpy/read/write, cancellation by drop, D-cache handling;
- DTC: the vector table per image, `run`;
- ELC software events.

- [ ] **Step 6: Commit**

```bash
git add embassy-ra tests
git commit -m "embassy-ra: elc software events and an event-driven dtc transfer"
```

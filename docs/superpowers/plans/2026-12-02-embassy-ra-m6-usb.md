# embassy-ra milestone 6: USB device (full-speed, then high-speed) — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `embassy-usb-driver` implementations for the RA8M2's USBFS (12 Mbit/s) and USBHS (480 Mbit/s, falling back to full-speed) in device mode, proven by a host program that enumerates and exercises the EK-RA8M2 over both USB-C ports.

**Architecture:** USBFS and USBHS are the same Renesas "pipe" controller with differences in FIFO width, buffer RAM, PHY start-up and speed. So one driver core in `embassy-ra/src/usb/` (the `Driver`, `Bus`, `ControlPipe` and `Endpoint` implementations, the pipe allocator, the interrupt handler) is generic over a sealed `Instance` trait, implemented by `USBFS` and `USBHS`. Each instance supplies its register block, FIFO access width, buffer plan, clock and PHY bring-up, and speed detection.
- **Clocks:** USBFS takes USBCLK = 48 MHz, from a new PLL2: MOSC 24 MHz → VCO 1920 MHz → PLL2Q = 480 MHz → /10. USBHS's PHY runs straight from MOSC (24 MHz, PHYSET.CLKSEL = 11).
- **Transfers:** FIFO transfers are CPU copies through CFIFO/D0FIFO (no DMA in this milestone).
- **Interrupts:** the interrupt handler clears each status bit it sees (write-0-to-clear) into atomics, then wakes the right waker, so neither edge nor level outputs can storm.
- **Host proof:** a host crate, `tests/ra-usb-host` (std, `nusb`), plus `tests/ra/run-usb.sh`. The script flashes and runs a firmware test with probe-rs, then runs the host checks against the device while the firmware runs.

**Tech Stack:** as milestone 5, plus in-repo `embassy-usb-driver` (implemented) and `embassy-usb` (test firmware). Host side: `nusb` 0.2, `tokio` or `futures-lite` as nusb needs, `anyhow`.

**Spec:** `docs/superpowers/specs/2026-12-01-embassy-ra-design.md`:
- v1 scope "Data: … USB device, full-speed first, then high-speed";
- Milestone order item 6;
- "Driver APIs: follow Embassy conventions (`embassy-stm32`, `embassy-rp`)".

Kate's choices (2026-12-02): both J11 (FS) and J7 (HS) cabled to the test PC; a Rust host tool with nusb; FS and HS device in one plan.

The work is on branch `ra/m6-usb`, from `ra/m5-ospi`.

## Global Constraints

- Everything from milestones 1–5 holds:
  - MIT OR Apache-2.0; never open `ra-hal` / `ra-metapac`; Secure only;
  - commit messages short and lowercase, no co-author lines; never push;
  - cite manual sections; no allocation, locks or blocking in interrupt handlers;
  - each task's tests, the full suite at the end;
  - one final review whose findings are all fixed, Minors included.
- **Prerequisite (Kate, once, needs sudo):** before Task 3, install the udev rule `tests/ra-usb-host/99-embassy-ra-usb.rules` so that `SUBSYSTEM=="usb", ATTRS{idVendor}=="c0de", MODE="0666"`. Then plug the J11 and J7 cables into the test PC. The executor writes the file in Task 3 and stops to ask Kate to install it; that's an action outside the worktree.
- **Test device IDs:** VID 0xC0DE; PID 0xCAFE for USBFS tests, 0xCAFF for USBHS tests.
- **Manual:** `~/Skyline/ra8m2_som/docs/reference/mcu/ra8m2-group-users-manual-hardware/`:
  - ch42 USBFS (section 36), ch43 USBHS (section 37);
  - ch15 clocks: USBCKCR 9.2.x at SYSC+0x074 and USBCKDIVCR at +0x06C, with the switch procedure in 9.2.44; PLL2CCR/PLL2CCR2/PLL2CR at 9.2.9–9.2.11; Table 9.1 PLL ranges;
  - ch17 MSTPCRB: MSTPB11 USBFS, MSTPB12 USBHS;
  - ch20 events: USBFS_USBI 0x09A, USBFS_USBR 0x09B; USBHS_USBIR 0x2C3.
- **Registers (both blocks):**
  - USBFS is at 0x4025_0000 and USBHS at 0x4035_1000. Registers are 16-bit except the FIFO ports (USBFS 16-bit, USBHS 32-bit).
  - Status bits are **write 0 to clear, 1 elsewhere**, and never 0 to a bit that reads 0. This covers INTSTS0 (VBINT, RESM, SOFR, DVST, CTRT, VALID), BRDYSTS, NRDYSTS and BEMPSTS (36.2.16 notes, 37.2.x).
  - PID moves (36.2.35): NAK→STALL write 10; BUF→STALL write 11; STALL→NAK 10 then 00; STALL→BUF 00 then 01. After software BUF→NAK, wait for PBUSY = 0. SQCLR/SQSET only with PID = NAK.
  - Pipe configuration (DCPCFG, DCPMAXP, PIPECFG, PIPEBUF, PIPEMAXP, PIPEPERI, ACLRM, SQCLR) changes only with PID = NAK, PBUSY = 0 and the pipe in no CURPIPE (36.3.4.1, 37.3.7.1). ACLRM goes 1 then 0, ≥ 100 ns apart.
  - FIFO port: write CURPIPE (+ ISEL for the DCP, + MBW) in one write, read back until it matches, wait for FRDY. Short packet: BVAL. ZLP in: FRDY with DTLN = 0, then BCLR. ZLP out: BCLR | BVAL.
  - USBFS: 16-bit MBW = 1, byte N in [7:0]. USBHS: MBW = 10 (32-bit); with BIGEND = 0, 16-bit tail accesses go to CFIFOH (+2) and 8-bit to CFIFOHH (+3) (Tables 37.7/37.8, to be confirmed on hardware).
- **Control transfers (36.3.9.2 / 37.3.9.2):**
  - On SETUP: VALID, PID = NAK, CCPL = 0, and the request in USBREQ/USBVAL/USBINDX/USBLENG (read there, not from the FIFO). Clear VALID before any response.
  - CTRT with CTSQ: 001 read data, 011 write data, 101 no-data status, 010/100 status stages, 000 end, 110 sequence error (hardware stalls).
  - To finish: PID = BUF and CCPL = 1.
  - **SET_ADDRESS is answered by hardware** (bmRequestType 0, wIndex 0, wLength 0, wValue ≤ 0x7F, not Configured): `accept_set_address` does nothing on the bus.
- **Pipes:**
  - DCP: 64 B, CFIFO only.
  - Pipes 1–2: bulk or isochronous.
  - Pipes 3–5: bulk.
  - Pipes 6–9: interrupt, at most 64 B even at HS.
  - Each pipe is one direction, EPNUM 1–15.
  - USBFS buffers are fixed: bulk 64 B, double-buffer capable on 1–5; interrupt 64 B single.
  - USBHS buffer RAM is 136 blocks of 64 B. Blocks 0–3 are the DCP and 4–7 pipes 6–9 (by hardware). Blocks 8–135 are for pipes 1–5 via PIPEBUF: BUFNMB 7:0 and BUFSIZE 14:10 = (size / 64) − 1, so a pipe uses (BUFSIZE+1) × (DBLB+1) blocks.
  - HS bulk MPS is 512; FS MPS is at most 64.
- **USBFS start (36.3.1, 36.4.4):**
  1. USBCLK at 48 MHz, then MSTPB11 = 0.
  2. P814/P815 PFS.PMR = 1 before touching USBFS.
  3. SYSCFG.SCKE = 1, read back.
  4. DCFM = 0, DRPD = 0, then USBE = 1.
  5. Clear INTSTS0/1, enable INTENB0 (VBSE, DVSE, CTRE, BRDYE, NRDYE, BEMPE, RSME), and leave INTENB1 = 0.
  6. Once VBUS is present (VBSTS read equal 3 times), DPRPU = 1. Without a VBUS pin, attach at once.
- **USBHS start (Fig 37.2):**
  1. MOSC running, MSTPB12 = 0.
  2. BUSWAIT.BWAIT = ceil(41 ns × PCLKA) − 2, which is 4 at 125 MHz.
  3. SYSCFG: DCFM = 0, HSE = 1 (or 0 for FS-only), DRPD = 0.
  4. PHYSET: HSEB = 0, CLKSEL = 11 (24 MHz); wait 1 µs.
  5. DIRPD = 0; wait 1 ms.
  6. PLLRESET = 0 (never back to 1).
  7. LPSTS.SUSPENDM = 1.
  8. Poll PLLSTA.PLLLOCK.
  9. USBE = 1; clear INTSTS0/1; enable interrupts. SOFCFG.INTL = 1 (level).
  10. PL1CTRL1: L1RESPEN = 1, L1RESPMD = 10 (STALL LPM tokens; embassy-usb's bcdUSB 0x0210 with LPM = 0 requires it, Table 37.35).
  11. On VBUS: CNEN = 1, then DPRPU = 1.
  12. Speed: DVSTCTR0.RHST after the reset DVST (010 FS, 011 HS).
- **EK-RA8M2 wiring:**
  - FS: J11; device role needs **P500 low** (EK manual 5.4.1); USB_VBUS on P407 (PSEL 19).
  - HS: J7; device role needs **PD07 low** (6.2). USBHS_VBUS on P408 (PSEL 20) goes through a board switch (`USBHS_VBUS_SEL`), unconfirmed: the HS driver starts with VBUS sensing optional, and the test attaches without it.
  - The tests drive P500/PD07 low as GPIO outputs (board wiring, not driver API).
  - USB DP/DM are dedicated pins (P814/P815 for USBFS need PMR; USBHS DP/DM/RREF are fixed).

## Review Focus

1. **A control request the device rejects, or a new SETUP during a control transfer** (VALID set again): `ControlPipe` must abandon the old stage cleanly and serve the new SETUP. A STALLed request must not wedge endpoint 0. Test: `usb_fs` and `usb_hs` send an unknown vendor request (expect a STALL), then a good one.
2. **The host clearing a halt (CLEAR_FEATURE ENDPOINT_HALT) or the device setting one:** the data toggle must be reset (SQCLR) and the endpoint must work after. Test: a vendor request makes the device stall EP1 OUT; the host sees `Stall`, clears the halt, and echoes again.
3. **Transfers of exactly MPS multiples (ZLP), 0-byte, and partial-packet sizes; a host read smaller than what the device sends:** no hangs, and data intact. Test: bulk echo of 0, 1, MPS−1, MPS, MPS+1, 2×MPS, 4095 and 4096 bytes on both speeds, with the device writing a ZLP after MPS multiples.
4. **Cable unplug / host re-enumeration / bus reset in the middle of a transfer:** a pending `read`/`write` returns `EndpointError::Disabled`, and the device enumerates again. Test: the firmware detaches (`Bus::disable`, DPRPU = 0) and re-enables mid-stream. The host sees the device go and come back and echoes again; a pending endpoint read in firmware returns `Disabled`.
5. **An HS device negotiated at full speed, or endpoint sizes the hardware can't carry:** `alloc_endpoint_*` refuses impossible requests: interrupt MPS > 64; bulk MPS not 8/16/32/64 (FS) or 512 (HS); more than 5 bulk or 4 interrupt pipes; isochronous on pipes other than 1–2; HS buffer RAM exhausted. The HS driver with `high_speed: false` enumerates at full speed. Test: host unit tests of the allocator; hardware `usb_hs` in FS-only mode.

---

### Task 1: PLL2, USB clocks, blocks and pins

**Files:**
- Modify (ra-data): `ra-data-gen/src/extract.rs` (BLOCKS gains `("USBFS", "usbfs_v1")` and `("USBHS", "usbhs_v1")`); `metapac-check` (`usb_blocks`: USBFS SYSCFG at 0x4025_0000, DCPCTR at 0x060, PIPE9CTR at 0x080, D1FIFOSEL at 0x02C; USBHS PHYSET at 0x4035_103E, PIPEBUF at 0x06A, PL1CTRL1 at 0x144, LPSTS at 0x102); regenerate.
- Modify: `embassy-ra/src/rcc/plan.rs` and `ra8m2.rs` and `mod.rs`:
  - `Config::pll2: Option<Pll2>`;
  - `Pll2::usb_24mhz()` = PL2IDIV /1, ×80 (1920 MHz VCO), P /8, Q /4, R /4;
  - `Clocks::pll2q: Hertz` (0 when off);
  - PLL2 start in `apply`, checked against Table 9.1's PLL2 input/VCO/output ranges;
  - `rcc::set_usbclk(src, div)` (9.2.44).
- Modify: `embassy-ra/build.rs` (`foreach_usb_pin!`: USB_VBUS PSEL 19 → `VbusPin<USBFS>`, USBHS_VBUS PSEL 20 → `VbusPin<USBHS>`).
- Create: `embassy-ra/src/usb/mod.rs` (skeleton: `Instance`, pin traits, `usbclk_plan`).
- Test: `tests/ra/src/bin/usb_clocks.rs`; host tests.

**Interfaces:**
- Produces:
  - `rcc::Pll2`;
  - `rcc::Config { pll2, .. }`;
  - `Clocks::pll2q`;
  - `pub(crate) fn usbclk_plan(source: Hertz) -> Option<u8 /*USBCKDIV code*/>`: a division giving exactly 48 MHz;
  - `pub(crate) fn set_usbclk(src: UsbClkSrc, div: u8)`;
  - `pub trait VbusPin<T: Instance>`.
- Plan decision: `rcc::Config::pll_1ghz` leaves PLL2 off. USB users add `config.pll2 = Some(Pll2::usb_24mhz())`; `Config::pll_1ghz_usb(mosc)` is the convenience.

- [ ] **Step 1: Write the failing tests.**
  - Host tests:
    - `plan(&Config::pll_1ghz_usb(Hertz::mhz(24)))` gives `pll2q == Hertz(480_000_000)`, while `pll_1ghz` gives `pll2q == Hertz(0)`.
    - A PLL2 VCO outside Table 9.1's range → `ConfigError::Pll2VcoOutOfRange`.
    - `usbclk_plan(Hertz(480_000_000)) == Some(0b0111)` (/10); `usbclk_plan(Hertz(48_000_000)) == Some(0)`; `usbclk_plan(Hertz(333_333_333)) == None`.
  - ra-data: `metapac-check usb_blocks`.
  - Hardware test `usb_clocks`:
    - Under `pll_1ghz_usb`, OSCSF.PLL2SF = 1 and USBCKCR = PLL2Q (1001) with USBCKDIVCR /10.
    - USBFS: after MSTPB11 = 0, `SYSCFG.SCKE` set reads back 1 (the module clock runs).
    - `clocks().pll2q == 480 MHz`.
    - `dual_hello` still passes (`Clocks` layout).
- [ ] **Step 2: Run; see them fail.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run.** Host tests, `metapac-check`, `usb_clocks`, plus `clocks`, `ospi_pins` and `dual_hello` (Clocks users) → `Test OK`.
- [ ] **Step 5: Commit** ra-data "ra-data: usbfs and usbhs blocks"; embassy "embassy-ra: pll2 and usb clocks".

### Task 2: the shared core: pipe allocation and register helpers (host-tested)

**Files:** Create `embassy-ra/src/usb/pipes.rs` (allocator, PIPEBUF plan, PID sequences, the W0C mask). Modify `usb/mod.rs`. Host tests only.

**Interfaces:**
- Produces:
  - `pub(crate) enum Speed { Full, High }`.
  - `pub(crate) struct PipePlan { pipe: u8, type_: EpType, dir_in: bool, epnum: u8, mps: u16, dblb: bool, bufnmb: u8, bufsize: u8 }`.
  - `pub(crate) struct Allocator { … }` with `fn alloc(&mut self, ep_type: EndpointType, dir_in: bool, mps: u16, speed_cap: Speed, hs_buffers: bool) -> Result<PipePlan, EndpointAllocError>`.
    - Pipe choice: bulk takes 3–5 first, then 1–2; interrupt takes 6–9; isochronous takes 1–2.
    - EPNUMs are assigned 1, 2, … per direction, unique per direction.
    - Bulk is double-buffered when buffers allow.
    - HS PIPEBUF: blocks from 8 upwards.
  - `pub(crate) fn pid_writes(from: Pid, to: Pid) -> &'static [u16]`.
  - `pub(crate) fn w0c(clear: u16) -> u16` (= `!clear`).
  - `pub(crate) fn valid_mps(ep_type, mps, speed_cap) -> bool`.

- [ ] **Step 1: Write the failing host tests:**
  - `alloc_bulk_fs`: 5 bulk endpoints get pipes 3, 4, 5, 1, 2; the 6th → `Err`.
  - `alloc_interrupt`: 4 interrupt → 6, 7, 8, 9; the 5th → `Err`; MPS 65 → `Err`.
  - `alloc_iso_only_pipes_1_2`: after bulk took 1–2, iso → `Err`.
  - `epnum_per_direction`: IN and OUT bulk both get EPNUM 1 on different pipes.
  - `bulk_mps_rules`: FS accepts 8/16/32/64 and rejects 512; HS accepts 512 (and 8–64, as FS fallback sizes) and rejects 100.
  - `hs_pipebuf`:
    - Five HS bulk 512 B double-buffered → BUFNMB 8, 24, 40, 56, 72 with BUFSIZE 7 (16 blocks each).
    - A sixth request for buffer space beyond block 135 (e.g. iso 1024 ×2 on top) → `Err`.
  - `pid_sequences`: NAK→STALL `[0b10]`; BUF→STALL `[0b11]`; STALL→NAK `[0b10, 0b00]`; STALL→BUF `[0b00, 0b01]`; NAK→BUF `[0b01]`.
  - `w0c_mask`: `w0c(1 << 12) == 0xEFFF`.
- [ ] **Step 2: Run; see them fail** (missing names).
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run** host tests → pass.
- [ ] **Step 5: Commit** "embassy-ra: usb pipe allocator".

### Task 3: USBFS device driver, the host tool, and the FS tests

**Files:**
- Create: `embassy-ra/src/usb/driver.rs` (`Driver`, `Bus`, `ControlPipe`, `Endpoint<In/Out>`, `InterruptHandler<T>`, generic over `T: Instance`), `embassy-ra/src/usb/fs.rs` (`impl Instance for USBFS`: clock, start, 16-bit FIFO).
- Create: `tests/ra-usb-host/` (`Cargo.toml` std crate with `nusb`, `anyhow`, `futures-lite`; `src/main.rs`; `99-embassy-ra-usb.rules`).
- Create: `tests/ra/run-usb.sh`: start `cargo run --release --bin $1` in the background, run `cargo run --manifest-path ../ra-usb-host/Cargo.toml -- $2`, and pass only if both succeed. The firmware waits for the host's "done" vendor request, then calls `pass()`.
- Create: `tests/ra/src/bin/usb_fs.rs`. Modify `tests/ra/Cargo.toml` (embassy-usb path dependency).

**Interfaces:**
- Consumes: Task 1 (clocks, pins); Task 2 (allocator, `pid_writes`, `w0c`).
- Produces:
  - `pub struct Driver<'d, T: Instance>`, with `Driver::new_fs(peri: Peri<'d, USBFS>, irq: impl Binding<T::Interrupt, InterruptHandler<T>>, vbus: Option<Peri<'d, impl VbusPin<USBFS>>>)`.
    - `T::Interrupt` is the slot bound to `USBFS_USBI`.
    - USBR (resume in standby) is out of scope.
  - It implements `embassy_usb_driver::{Driver, Bus, ControlPipe, EndpointIn, EndpointOut}`.
  - `Bus::poll` yields `Reset` (DVST with DVSQ = 001), `Suspend`/`Resume` (DVSQ 1xx / RESM), and `PowerDetected`/`PowerRemoved` (VBINT + 3 equal VBSTS reads; with no VBUS pin, `PowerDetected` once at enable).
  - `remote_wakeup` writes WKUP (only when suspended).
  - The handler clears status bits into atomics and wakes; `Bus`, `ControlPipe` and the endpoints wait on those.
- **Firmware test (`usb_fs`):**
  - P500 low; `embassy-usb` with VID/PID C0DE:CAFE, manufacturer "embassy-ra", product "usb_fs".
  - A vendor interface with bulk OUT EP1 and bulk IN EP1 (MPS 64) that echo each OUT transfer back on IN, writing a ZLP after MPS multiples.
  - Interrupt IN EP2 (MPS 8) that sends a counter every 10 ms.
  - Vendor control requests:
    - 0x01 IN returns `wLength` bytes of `i as u8`;
    - 0x02 OUT stores the data, and 0x03 IN returns it;
    - 0x04 stalls EP1 OUT (`set_stalled`);
    - 0x05 makes the firmware detach for 200 ms and re-attach;
    - 0x06 is "done";
    - anything else → `reject` (STALL).
- **Host checks (`ra-usb-host usb_fs`)**, each a hard failure if wrong:
  1. The device appears within 10 s with C0DE:CAFE at `Speed::Full`, with the strings above.
  2. Control IN 0x01 at lengths 0, 1, 63, 64, 65, 200: data correct.
  3. Control OUT 0x02 then IN 0x03 at 1, 64, 130 bytes: round trip.
  4. Unknown request 0x7F → `Stall`; then 0x01 still works.
  5. Bulk echo at lengths 0, 1, 63, 64, 65, 128, 4095, 4096: each echo equal.
  6. Request 0x04: a bulk OUT → `Stall`; `clear_halt(EP1 OUT)`; the echo works again.
  7. Interrupt IN: 10 reads, a strictly increasing counter.
  8. Request 0x05: the device disappears and reappears within 5 s; the echo works.
  9. A 1 MiB bulk echo: throughput printed (MB/s).
  10. Request 0x06.
  - The firmware also checks that its pending EP1 read during the 0x05 detach returned `EndpointError::Disabled`.
- [ ] **Step 1: Write the failing tests:** the firmware test and the host checks, plus `run-usb.sh` and the udev rule file. **Stop and ask Kate** to install the udev rule and plug J11 (if not done), via AskUserQuestion.
- [ ] **Step 2: Run** `./run-usb.sh usb_fs usb_fs`. Expected: compile failure (no `usb::Driver`).
- [ ] **Step 3: Implement** `driver.rs` and `fs.rs`.
- [ ] **Step 4: Run** `./run-usb.sh usb_fs usb_fs` → host "all checks passed" and firmware `Test OK`. Re-run `usb_clocks`.
- [ ] **Step 5: Commit** "embassy-ra: usbfs device driver".

### Task 4: USBHS device driver and the HS tests

**Files:**
- Create: `embassy-ra/src/usb/hs.rs` (`impl Instance for USBHS`: PHY bring-up, BUSWAIT, 32-bit FIFO with byte-lane tails, PIPEBUF, LPM STALL, RHST speed, INTL level).
- Modify: `driver.rs` (speed-dependent MPS checks, PIPEBUF writes), `tests/ra-usb-host/src/main.rs` (`usb_hs`, `usb_hs_fs` check sets), `embassy-ra/README.md` (a USB section).
- Test: `tests/ra/src/bin/usb_hs.rs`, `tests/ra/src/bin/usb_hs_fs.rs`.

**Interfaces:**
- Consumes: Tasks 2–3.
- Produces:
  - `Driver::new_hs(peri: Peri<'d, USBHS>, irq, vbus: Option<Peri<'d, impl VbusPin<USBHS>>>, config: HsConfig)`, where `pub struct HsConfig { pub high_speed: bool /* default true */ }`.
  - `Driver::speed(&self) -> Option<Speed>` after reset.
- **Firmware `usb_hs`:** as `usb_fs` with PID C0DE:CAFF, product "usb_hs", PD07 low, bulk MPS 512, interrupt EP2 MPS 64.
- **Firmware `usb_hs_fs`:** `high_speed: false`, bulk MPS 64.
- **Host checks:**
  - `usb_hs`: as `usb_fs`, at `Speed::High`, with echo lengths 0, 1, 511, 512, 513, 1024, 4095, 4096, 65536. A 16 MiB bulk echo prints throughput and asserts ≥ 10× the FS figure from Task 3's run (the FS figure is recorded in the ledger).
  - `usb_hs_fs`: `Speed::Full` on J7 with the same checks as `usb_fs`.
- [ ] **Step 1: Write the failing tests** (both firmware tests and host check sets).
- [ ] **Step 2: Run; see them fail** (no `new_hs`).
- [ ] **Step 3: Implement.** If the byte-lane tails misbehave (odd lengths 1, 511, 513, 4095 fail), compare low-lane access against Tables 37.7/37.8 and ledger what the hardware does.
- [ ] **Step 4: Run** `./run-usb.sh usb_hs usb_hs` and `./run-usb.sh usb_hs_fs usb_hs_fs` → pass. Re-run `./run-usb.sh usb_fs usb_fs`. Then the full suite: every single-core and dual-core test, the three USB pairs, host tests, examples, and the feature builds (including `pkg-bga169`; check whether the USBHS pins exist on that package).
- [ ] **Step 5: Commit.** First add a README USB section: the clocks, the board role pins, VBUS sensing, the endpoint limits, speeds, LPM, and the host test setup. Commit "embassy-ra: usbhs device driver".

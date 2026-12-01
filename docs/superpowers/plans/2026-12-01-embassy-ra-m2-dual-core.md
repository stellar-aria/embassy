# embassy-ra milestone 2: the M33, the runtime claim, IPC — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Run Embassy on both RA8M2 cores: the M85 starts the M33, each core has its own `init` and executor, peripherals
are claimed at runtime in shared HAL state, and the cores notify each other through IPC. Every piece is proven by a
host test or a two-core hardware test on the EK-RA8M2.

**Architecture:**
- One binary per core. The M85 runs `init_primary`, writes the shared HAL state, and starts the M33 with
  `start_secondary(vector_address)`. The M33 runs `init_secondary`, which attaches to that state.
- The shared state is a `#[repr(C)]` struct in a `.shared_hal` section, placed by a linker fragment the HAL ships, at an
  address both images' `memory.x` agree on. Cross-core mutual exclusion is IPC hardware semaphore 0 plus the local
  critical section.
- Hardware tests: the M85 test is the driver and logs through defmt/RTT. Its M33 partner reports into a test mailbox in
  shared SRAM, which the M85 reads and asserts on.

**Tech Stack:** as milestone 1 (Rust 1.97, `thumbv8m.main-none-eabihf` for both cores, `embassy-executor`,
`embassy-time` `tick-hz-62_500_000`, `embassy-hal-internal`, probe-rs 0.31 with the on-board J-Link), plus
`embassy-futures` and `embassy-sync`'s `AtomicWaker`.

**Spec:** `docs/superpowers/specs/2026-12-01-embassy-ra-design.md` (branch `ra/design`), "Decided → Dual core",
"Peripheral ownership", "M33 start-up boundary", and milestone 2 of "Milestone order". Builds on branch `ra/m1`
(plan `docs/superpowers/plans/2026-12-01-embassy-ra-m1-foundation.md`).

## Global Constraints

- Everything from milestone 1's Global Constraints still holds: MIT OR Apache-2.0; never open `ra-hal` / `ra-metapac`;
  Secure only; commit messages short and lowercase; never push.
- Branch `ra/m2` in the Embassy fork, from `ra/m1`.
- Manual: `~/Skyline/ra8m2_som/docs/reference/mcu/ra8m2-group-users-manual-hardware/` (ch08 CPU, ch09 IPC, ch20 ICU,
  ch28 GPT, ch17 low power / MSTP). Cite the section in a comment wherever a register value comes from it.
- **CPU1 start (ch08 2.6, 2.9.1.7–9):** write `CPU1INITVTOR` = the M33 vector table address (bits 6:0 ignored, so it
  must be 128-byte aligned), leave `CPU1WAITCR.CPUWAIT` = 0, write `CPU1ACTCSR` = `0xA501` (KEY 0xA5, ACTREQ), then wait
  for `CPU1ACTCSR.ACT` (bit 7) = 1. The M33 boots Secure from `CPU1INITVTOR`.
- **Which core am I:** `CPU_CTRL.CPUIDR.CPUID` (bit 0): 0 = CPU0 (M85), 1 = CPU1 (M33).
- **IPC (ch09):** `IPCSEMn` (n = 0–15): a read returns LOCK and sets it, so reading 0 means acquired; write 0 to
  release. `IPCiISET0.SETn` raises IRQn to CPU i, `IPCiSTA0.IRQn` shows it, `IPCiCLR0.CLRn` clears it. `IPCiTXD0` /
  `IPCiRXD0` are message FIFO i0 (written by the other core, read by CPU i), with `IPCiSTA0.RDY`/`FULL`. ICU event
  `IPC_IRQ0` = 0x05B, `IPC_IRQ1` = 0x05C (Table 14.5). IRQ0 and FIFO i0 share one interrupt.
- **IPCSEM0 is the HAL's lock.** Applications may use IPCSEM1–15.
- **Memory map for the tests (SRAM 0x2200_0000–0x221A_0000):**
  - M85 image: `RAM` 0x2200_0000, 1024K.
  - M33 image: `RAM` 0x2210_0000, 512K. Its vector table sits at 0x2210_0000, which is 128-byte aligned.
  - `SHARED` 0x2218_0000, 4K: the HAL's `.shared_hal` section.
  - `MAILBOX` 0x2218_1000, 4K: the test mailbox (tests only).
- **Per-core resources:** each core has its own ICU (ICU0/ICU1 share an address, ch20 14.2), so IEL slots are per core.
  Ports, PFS, `MSTPCRx`, GPT channels, DMA channels and `GTCLKCR` are shared between cores.
- **GPT clock:** `GTCLKCR.BPEN` is common to all GPT channels and may only change while GPT0 is module-stopped
  (ch28 22.2.47). `init_primary` sets it to 1 before any time driver starts. Time drivers no longer write it.
- **Default time-driver timers:** `time-driver-gpt320` (M85, as milestone 1) and `time-driver-gpt321` (M33). GPT1
  events: `GPT1_CCMPA` 0x18A, `GPT1_CCMPB` 0x18B, `GPT1_OVF` 0x190. GPT1 module stop is `MSTPCRE.MSTPE30`. Both run at
  PCLKD / 4 = 62.5 MHz.
- **Loading the M33 image (ruling):** milestone 1 showed probe-rs can't attach while the powered-down M33 is listed.
  So both ELFs are loaded through the M85's access port, not through `_CPU1`:
  1. `probe-rs download` loads the M33 ELF into its SRAM.
  2. `probe-rs run` loads and runs the M85 ELF, which starts the M33.

  This deviates from the spec's "through the `_CPU0` and `_CPU1` J-Link devices". If SRAM doesn't survive `run`'s
  reset, the fallback is to embed the M33 image in the M85 ELF and copy it before starting (Task 1 decides).

## Review Focus

1. **`start_secondary` called when the M33 is already running** (twice, or by a program started after a debugger
   reset that didn't reset CPU1): it returns `Err(StartError::AlreadyRunning)`, not a hang or a second start. Pinned in
   Task 2 (`dual_start`, second call).
2. **`init_secondary` with no valid shared state** (the M85 didn't run `init_primary`, or the images were built from
   different HAL/metapac versions): it panics naming the cause (`no primary` / `layout mismatch`), never runs on
   garbage. Pinned in Task 2 (host tests on `SharedState::check`).
3. **Shared state left by a previous run** (the debugger resets the chip and SRAM keeps the old claim table):
   `init_primary` re-initializes it unconditionally, so the old claims don't leak into the new run. Pinned in Task 3
   (`dual_claim` runs twice in a row in the runner).
4. **Both cores doing read-modify-write on one shared register** (`MSTPCRE`, a port's `PCNTR1`, `PWPR`/PFS): no lost
   updates. Pinned in Task 4 (`dual_rmw_race`).
5. **A claim from the other core:** it fails with the owning core named, and dropping the driver releases the claim so
   the other core can then take it. Pinned in Task 3 (`dual_claim`).

---

## File Structure

| File | Responsibility |
|---|---|
| `embassy-ra/src/cpu.rs` | `Core`, `Core::current()`, `start_secondary`, `StartError` |
| `embassy-ra/src/shared.rs` | `SharedState` (`#[repr(C)]`, `.shared_hal`), its init/check, `with_lock` (IPCSEM0 + critical section) |
| `embassy-ra/src/claim.rs` | `Resource`, `ClaimError`, the pure `ClaimTable` logic (host-tested), `try_claim` / `release` on the shared table |
| `embassy-ra/src/ipc.rs` | IPC signals and FIFO words, `InterruptHandler` |
| `embassy-ra/src/interrupt.rs` | add typed IEL interrupts (`interrupt_mod!`), `bind_interrupts!`, slot claims |
| `embassy-ra/src/time_driver.rs` | parameterized over GPT320/GPT321; no GTCLKCR write; MSTP under `with_lock` |
| `embassy-ra/src/gpio.rs` | pins claimed in `Flex::new`, released on drop; PFS and PCNTR1 under `with_lock` |
| `embassy-ra/src/lib.rs` | `init_primary`, `init_secondary` (replacing `init`) |
| `embassy-ra/build.rs` | `LAYOUT_HASH`, the peripheral index, `embassy-ra-shared.x` linker fragment |
| `tests/ra-mailbox/` | tiny no-deps crate: the test `Mailbox` at 0x2218_1000 and an M33 panic handler that records into it |
| `tests/ra-m33/` | the M33 halves of the dual tests (`src/bin/*.rs`), memory.x at 0x2210_0000 |
| `tests/ra/run-dual.sh` | builds the M33 bin, downloads it, runs the M85 bin |
| `tests/ra/src/bin/dual_*.rs` | the M85 halves |

---

### Task 1: two-image runner and a dual hello

**Files:**
- Create: `tests/ra-mailbox/{Cargo.toml,src/lib.rs}`, `tests/ra-m33/{Cargo.toml,.cargo/config.toml,build.rs,memory.x,src/bin/dual_hello.rs}`,
  `tests/ra/run-dual.sh`, `tests/ra/src/bin/dual_hello.rs`
- Modify: `tests/ra/memory.x` (RAM 0x2200_0000 1024K, plus `SHARED` and `MAILBOX` regions), `tests/ra/build.rs`,
  `tests/ra/README.md`

**Interfaces:**
- Produces:
  - `ra_test_mailbox::Mailbox`, `#[repr(C)]` with these fields:
    - `magic: AtomicU32`;
    - `stage: AtomicU32` (the M33 bumps it at each checkpoint);
    - `values: [AtomicU32; 16]`;
    - `panic_line: AtomicU32`, `panic_file: (AtomicU32 ptr, AtomicU32 len)`.

    `pub fn mailbox() -> &'static Mailbox` sits at 0x2218_1000 through the `.mailbox` section. `MAGIC_M33_ALIVE` =
    0x3333_A11E.
  - `ra_test_mailbox::wait_stage(n: u32, timeout_cycles: u32) -> Result<(), u32>`, used by the M85.
  - In `ra-m33`, a `#[panic_handler]` that records the location into the mailbox and loops.
  - `run-dual.sh <name>` runs:
    1. `cargo build --release --bin <name>` in `tests/ra-m33`;
    2. `probe-rs download --chip-description-path ../ra/R7KA8M2JF.yaml --chip R7KA8M2JF --probe 1366:1024:001082214826 <m33 elf>`;
    3. `cargo run --release --bin <name>` in `tests/ra`.

    It exits with the M85 run's status.
  - Convention: every dual test has the same `<name>` in both crates.

- [ ] **Step 1: Write `dual_hello` on both sides**

The M33 side is `#![no_std] #![no_main]` with `cortex-m-rt` and no HAL (raw `CPUIDR` read):
- reads `CPU_CTRL.CPUIDR` (0x4000_F078);
- stores it in `values[0]`;
- stores `MAGIC_M33_ALIVE` in `magic`;
- loops.

The M85 side, also without `embassy-ra` (no `start_secondary` yet):
- clears the mailbox;
- writes `CPU1INITVTOR` = 0x2210_0000 and `CPU1ACTCSR` = 0xA501 through `embassy_ra::pac`;
- waits up to 10 ms for `magic`;
- asserts `values[0] == 1`;
- calls `pass()`.

- [ ] **Step 2: Run it**

Run: `cd tests/ra && ./run-dual.sh dual_hello`
Expected: `Test OK`, exit 0. If the M33 never reports, check whether SRAM survived `probe-rs run`'s reset (read
0x2210_0000 back over J-Link). If it didn't, switch to the embedded-image fallback in Global Constraints and ledger the
ruling.

- [ ] **Step 3: Run the milestone 1 tests at the new RAM origin**

Run: all 11 milestone 1 bins.
Expected: 11 × `Test OK`.

- [ ] **Step 4: Commit**

```bash
git add tests/ra tests/ra-m33 tests/ra-mailbox
git commit -m "tests/ra: two-image runner, m33 partner crate, test mailbox"
```

---

### Task 2: `start_secondary`, shared state, `init_primary` / `init_secondary`

**Files:**
- Create: `embassy-ra/src/{cpu.rs,shared.rs}`
- Modify: `embassy-ra/src/lib.rs`, `embassy-ra/src/rcc/{mod.rs,ra8m2.rs}`, `embassy-ra/build.rs`, the milestone 1
  tests and `examples/ra8m2` (`init` → `init_primary`)
- Test: host tests in `shared.rs`; `tests/ra/src/bin/dual_start.rs`, `tests/ra-m33/src/bin/dual_start.rs`

**Interfaces:**
- Consumes: Task 1's mailbox and runner.
- Produces:
  - `embassy_ra::cpu::Core { Cpu0, Cpu1 }`, `Core::current() -> Core` (from CPUIDR).
  - `embassy_ra::cpu::start_secondary(vector_address: u32) -> Result<(), StartError>`.
    `StartError { Misaligned, AlreadyRunning, NotPrimary, TimedOut }`.
  - `embassy_ra::init_primary(config: Config) -> Peripherals`, which replaces `init`. Order:
    1. clocks;
    2. `GTCLKCR.BPEN` = 1;
    3. shared state re-initialized: magic, `LAYOUT_HASH`, clocks, empty claims;
    4. time driver.
  - `embassy_ra::init_secondary() -> Peripherals`. It checks the shared state (panics `"embassy-ra: no primary"` if
    the magic is absent, `"embassy-ra: layout mismatch"` if the hash differs), takes clocks from it, and starts the
    `time-driver-gpt321` driver if enabled. It never writes clock registers.
  - `rcc::clocks()` works on both cores (it reads the shared state's copy).
  - `shared::SharedState { magic: u32, layout_hash: u32, clocks: Clocks, claims: ClaimTable }`, `#[repr(C)]`.
    `SharedState::check(&self, expected_hash) -> Result<(), SharedError { NoPrimary, LayoutMismatch }>` is pure.
  - `shared::with_lock<R>(f: impl FnOnce() -> R) -> R`: a local critical section, then spin on an IPCSEM0 read until
    it returns 0, run `f`, write IPCSEM0 = 0.
  - `build.rs` emits:
    - `pub(crate) const LAYOUT_HASH: u32`: FNV-1a over the chip name, the HAL version and the ordered peripheral/pin
      list;
    - `embassy-ra-shared.x` in OUT_DIR (with a link-search): `SECTIONS { .shared_hal (NOLOAD) : ALIGN(8) { KEEP(*(.shared_hal)) } > SHARED } INSERT AFTER .bss;`.

    Binaries add `-Tembassy-ra-shared.x` and define a `SHARED` region in `memory.x`.

- [ ] **Step 1: Write the failing host tests** (in `shared.rs`, `#[cfg(test)]`)

```rust
#[test] fn fresh_state_checks_ok()          // SharedState::new(clocks, HASH).check(HASH) == Ok(())
#[test] fn zeroed_state_is_no_primary()     // all-zero SharedState: check(HASH) == Err(NoPrimary)
#[test] fn other_hash_is_layout_mismatch()  // new(clocks, HASH).check(HASH ^ 1) == Err(LayoutMismatch)
```

- [ ] **Step 2: Run them to see them fail**

Run: `cd embassy-ra && cargo test --features r7ka8m2jf --target x86_64-unknown-linux-gnu --lib shared`
Expected: compile error, `SharedState` not found.

- [ ] **Step 3: Implement `shared.rs` (pure parts) and make them pass**

Expected: 3 passed, plus milestone 1's 10.

- [ ] **Step 4: Write the failing hardware test `dual_start`**

- **M85:**
  - `init_primary(pll_1ghz)`;
  - `start_secondary(0x2210_0000)` returns `Ok`, and `CPU1ACTCSR.ACT` = 1;
  - a second `start_secondary(0x2210_0000)` returns `Err(AlreadyRunning)`;
  - `start_secondary(0x2210_0004)` returns `Err(Misaligned)`;
  - waits for mailbox stage 1, then asserts `values[0] == 1` (`Core::current()` on the M33) and
    `values[1] == 250_000_000` (`rcc::clocks().cpu1` read on the M33).
- **M33:** `init_secondary()`, then writes those two values and sets stage 1.

- [ ] **Step 5: Run it to see it fail**

Run: `./run-dual.sh dual_start`
Expected: compile error, `start_secondary` not found.

- [ ] **Step 6: Implement `cpu.rs`, `init_primary` / `init_secondary`, the linker fragment, and the rename**

Use the CPU1 start sequence in Global Constraints. `start_secondary` checks, in this order:
1. alignment (`vector_address & 0x7F != 0` → `Misaligned`);
2. `Core::current() == Cpu0`, else `NotPrimary`;
3. `ACT` already 1 → `AlreadyRunning`.

It then bounds the wait for `ACT` (`TimedOut`). Move the GTCLKCR write from `time_driver.rs` into `init_primary`.

- [ ] **Step 7: Run `dual_start` and the milestone 1 tests**

Expected: `dual_start` `Test OK`; 11 × `Test OK`; host 13 passed.

- [ ] **Step 8: Commit**

```bash
git add embassy-ra tests examples/ra8m2
git commit -m "embassy-ra: start_secondary, shared hal state, init_primary and init_secondary"
```

---

### Task 3: the runtime claim

**Files:**
- Create: `embassy-ra/src/claim.rs`
- Modify: `embassy-ra/src/{gpio.rs,interrupt.rs,time_driver.rs,shared.rs}`, `embassy-ra/build.rs`
- Test: host tests in `claim.rs`; `tests/ra/src/bin/dual_claim.rs`, `tests/ra-m33/src/bin/dual_claim.rs`

**Interfaces:**
- Consumes: `shared::with_lock`, `SharedState`, `Core`.
- Produces:
  - `claim::Resource`, an enum:
    - `Peripheral(u16)`, the index into `METADATA.peripherals` (build.rs emits `pub(crate) const PERIPHERAL_COUNT` and
      a `fn peripheral_index(name) -> u16` table for the singletons);
    - `Pin { port: u8, pin: u8 }`;
    - `Iel(u8)`, the current core's slot;
    - `DmaChannel(u8)`, 0–7.
  - `claim::ClaimError { resource: Resource, owner: Core }`.
  - `claim::ClaimTable`, `#[repr(C)]`:
    - owner nibbles for peripherals, pins (14 × 16) and DMA channels (8);
    - a per-core `[u32; 3]` bitmap for IEL slots;
    - pure methods `claim(&mut self, r, core) -> Result<(), ClaimError>` and `release(&mut self, r, core)`.

    Release by a non-owner does nothing. Claiming something the same core already owns is
    `Err(ClaimError { owner: that core })`.
  - `claim::try_claim(r: Resource) -> Result<(), ClaimError>` and `claim::release(r: Resource)` work on the shared
    table under `with_lock`, for the current core.
  - Drivers claim in their constructors and panic with the `ClaimError` (Embassy's convention for misuse):
    - `gpio::Flex::new` claims its `Pin` and `Drop` releases it;
    - the time driver claims its GPT peripheral and its three `Iel` slots;
    - `interrupt::bind` claims the slot.

- [ ] **Step 1: Write the failing host tests** (in `claim.rs`)

```rust
#[test] fn claim_then_other_core_fails()     // t.claim(Pin{6,0}, Cpu0) ok; t.claim(Pin{6,0}, Cpu1) == Err(ClaimError{ owner: Cpu0, .. })
#[test] fn release_then_other_core_succeeds() // claim Cpu0, release Cpu0, claim Cpu1 ok
#[test] fn release_by_non_owner_is_ignored()  // claim Cpu0, release Cpu1, claim Cpu1 still Err(owner Cpu0)
#[test] fn iel_slots_are_per_core()           // claim Iel(0) Cpu0 and Iel(0) Cpu1 both ok; Iel(0) Cpu0 again Err
#[test] fn dma_channels_are_shared()          // DmaChannel(3) Cpu0 ok; DmaChannel(3) Cpu1 Err(owner Cpu0)
#[test] fn every_resource_round_trips()       // for each peripheral index, pin, slot, channel: claim, release, claim by the other core ok
```

- [ ] **Step 2: Run them to see them fail**

Expected: compile error, `ClaimTable` not found.

- [ ] **Step 3: Implement `ClaimTable` and make the host tests pass**

Expected: 6 passed (19 in all).

- [ ] **Step 4: Write the failing hardware test `dual_claim`**

- **M85:**
  - `init_primary`;
  - takes `Output::new(p.P600, ..)`;
  - starts the M33 and waits for stage 1;
  - asserts the mailbox holds:
    - `values[0]` = 1, the M33's `try_claim(Pin{6,0})` was `Err` with owner Cpu0;
    - `values[1]` = 1, the M33's `Input::new(p.P009, Pull::Up)` succeeded and it holds the pin.
  - asserts its own `try_claim(Pin{0,9})` returns `Err(owner Cpu1)`;
  - sets `values[15]` = 1, asking the M33 to drop P009, and waits for stage 2;
  - asserts its own `try_claim(Pin{0,9})` returns `Ok`.
- **M33:** mirrors those steps, setting stage 1 after the first two and stage 2 after the drop.

`run-dual.sh` runs this test twice in a row (Review Focus 3).

- [ ] **Step 5: Run it to see it fail**

Expected: compile error, `claim` not found.

- [ ] **Step 6: Wire the claims into `gpio`, `interrupt::bind`, the time driver, and `init_primary`'s reset of the table**

- [ ] **Step 7: Run `dual_claim` (twice), `dual_start`, and the milestone 1 tests**

Expected: all `Test OK`.

- [ ] **Step 8: Commit**

```bash
git add embassy-ra tests
git commit -m "embassy-ra: runtime claim of peripherals, pins, iel slots and dma channels across cores"
```

---

### Task 4: cross-core read-modify-write and the M33 time driver

**Files:**
- Modify: `embassy-ra/src/{gpio.rs,time_driver.rs,shared.rs}`, `embassy-ra/Cargo.toml`
- Test: `tests/ra/src/bin/{dual_rmw_race,dual_time}.rs`, `tests/ra-m33/src/bin/{dual_rmw_race,dual_time}.rs`

**Interfaces:**
- Consumes: `with_lock`, the claim.
- Produces:
  - `shared::modify_mstp(reg: MstpReg, f: impl FnOnce(u32) -> u32)`, where `MstpReg { A, B, C, D, E }`: an RMW of
    `MSTPCRx` under `with_lock`. Every HAL write to `MSTPCRx` goes through it.
  - gpio's `modify_pfs` and `set_direction` run under `with_lock` instead of a bare critical section.
  - The time driver is generic over its channel, through a `const` table:
    - GPT320: events 0x181/0x182/0x187, MSTPE31;
    - GPT321: events 0x18A/0x18B/0x190, MSTPE30.

    Features `time-driver-gpt320` and `time-driver-gpt321` are mutually exclusive (`compile_error!`). The M33 test crate
    enables `time-driver-gpt321`.

- [ ] **Step 1: Write the failing hardware test `dual_rmw_race`**

Each core does 200 000 iterations of:
1. `modify_mstp(E, |v| v ^ bit)` on its own unused timer bit (M85: MSTPE29, GPT2; M33: MSTPE28, GPT3);
2. read `MSTPCRE` back and check its own bit has the value it just wrote.

The M33 reports its mismatch count in `values[0]`. The M85 asserts both counts are 0, and logs the iteration time.

- [ ] **Step 2: Run it to see it fail**

Expected: compile error, `modify_mstp` not found. (A version with a bare critical section is expected to report lost
updates. If time allows, run that variant once and log its count, as evidence the lock matters.)

- [ ] **Step 3: Implement `modify_mstp`; move gpio's register RMWs and the time driver's MSTP write under `with_lock`**

- [ ] **Step 4: Write the failing hardware test `dual_time`**

- **M33:** `init_secondary` with `time-driver-gpt321`. It times `Timer::after_millis(10)` with its own DWT CYCCNT at
  250 MHz, and reports the µs in `values[0]`.
- **M85:** runs its own `Timer::after_millis(10)` at the same time on GPT320, and asserts both are within
  9_950..=10_050 µs.

- [ ] **Step 5: Run it to see it fail**

Expected: compile error, feature `time-driver-gpt321` not found.

- [ ] **Step 6: Parameterize the time driver**

- [ ] **Step 7: Run `dual_rmw_race`, `dual_time`, `dual_claim`, `dual_start` and the milestone 1 tests**

Expected: all `Test OK`.

- [ ] **Step 8: Commit**

```bash
git add embassy-ra tests
git commit -m "embassy-ra: cross-core register locking, gpt321 time driver for the m33"
```

---

### Task 5: typed interrupts and IPC

**Files:**
- Create: `embassy-ra/src/ipc.rs`
- Modify: `embassy-ra/src/{interrupt.rs,lib.rs}`, `embassy-ra/Cargo.toml` (`embassy-futures`)
- Test: `tests/ra/src/bin/dual_ipc.rs`, `tests/ra-m33/src/bin/dual_ipc.rs`

**Interfaces:**
- Consumes: `interrupt::bind` (with its claim), `Core::current()`.
- Produces:
  - `embassy_hal_internal::interrupt_mod!(IEL0, …, IEL95)` in `interrupt.rs`, which gives
    `interrupt::typelevel::{IELn, Handler, Binding, Interrupt}`, plus an `embassy_ra::bind_interrupts!` macro in the
    form `embassy-rp` uses.
  - `ipc::InterruptHandler`: clears the incoming `IRQn` bits and wakes the matching waiters, and wakes the FIFO waiter on
    `RDY`.
  - `ipc::Ipc<'d>`:
    - `Ipc::new<I: Interrupt>(_irq: impl Binding<I, InterruptHandler>) -> Self`: binds `IPC_IRQ0` (0x05B) to `I`'s slot
      on this core and unmasks it.
    - `signal(&self, n: u8)`: raises IRQn on the other core.
    - `async fn wait(&self, n: u8)`: completes once the other core has signalled `n` since the last `wait(n)`.
    - `try_send(&self, w: u32) -> Result<(), Full>`, `async fn send(&self, w: u32)` (retries with `yield_now`) and
      `async fn recv(&self) -> u32`.

    Registers are chosen by `Core::current()`: incoming `IPC{me}STA0/CLR0/RXD0`, outgoing `IPC{other}ISET0/TXD0`.
    Signals 0–7 use an `[AtomicWaker; 8]` plus a pending `AtomicU8`. No allocation, locks or blocking in the handler.

- [ ] **Step 1: Write the failing hardware test `dual_ipc`**

Both cores bind `IEL5 => ipc::InterruptHandler`.
- **Ping-pong:** 1000 rounds. The M85 does `send(i)`; the M33 does `recv()` and `send(i * 3 + 1)`; the M85 does
  `recv()` and asserts it equals `i * 3 + 1`. The M85 logs the mean round-trip time.
- **Signals:** the M85 does `signal(2)`, the M33 does `wait(2).await` and then `signal(5)`, and the M85 does
  `wait(5).await`, with a 100 ms timeout on the M85 side (`embassy_time::with_timeout`).

This also pins down that `IPC_IRQ0` on each core's ICU is that core's incoming IRQ0. If it isn't, ledger the finding and
bind `IPC_IRQ1` with IRQ1/FIFO1 registers instead.

- [ ] **Step 2: Run it to see it fail**

Expected: compile error, `ipc` not found.

- [ ] **Step 3: Implement `interrupt_mod!`/`bind_interrupts!` and `ipc.rs`**

- [ ] **Step 4: Run `dual_ipc` and every dual and milestone 1 test**

Expected: all `Test OK`; host tests 19 passed.

- [ ] **Step 5: Commit**

```bash
git add embassy-ra tests
git commit -m "embassy-ra: typed iel interrupts, ipc signals and message fifo"
```

---

### Task 6: a two-core example and the README

**Files:**
- Create: `examples/ra8m2-m33/` (the M33 side: Cargo.toml, .cargo/config.toml, build.rs, memory.x,
  `src/bin/blinky_m33.rs`), `examples/ra8m2/src/bin/dual_blinky.rs`, `examples/ra8m2/run-dual.sh`
- Modify: `examples/ra8m2/memory.x` (+ `SHARED`), `embassy-ra/README.md`

**Interfaces:**
- Consumes: everything above.

- [ ] **Step 1: Write the example**

- **M85 (`dual_blinky`):** `init_primary`, start the M33, blink LED1 (P600) every 250 ms, and `signal(0)` on each
  toggle.
- **M33 (`blinky_m33`):** `init_secondary`, `wait(0)`, and toggle LED2 (P303).

The two LEDs blink together, driven by the two cores.

- [ ] **Step 2: Run it**

Run: `cd examples/ra8m2 && ./run-dual.sh dual_blinky blinky_m33`
Expected: the M85's defmt count rises every 250 ms. The M85 also reads PORT3 PODR bit 3 back on each toggle and logs
it; it must alternate in step with LED1's bit (you can't see the LEDs).

- [ ] **Step 3: Update `embassy-ra/README.md`**

Cover:
- the dual-core model (`init_primary` / `start_secondary` / `init_secondary`);
- the shared section and the `SHARED` region both images must define;
- IPCSEM0 reserved for the HAL;
- the claim and its panics;
- IPC;
- the M33 time driver;
- the two-image runner.

- [ ] **Step 4: Run every test once more**

Run: `cd tests/ra && for t in <the 11 milestone 1 bins>; do cargo run --release --bin $t || exit 1; done && for t in dual_hello dual_start dual_claim dual_rmw_race dual_time dual_ipc; do ./run-dual.sh $t || exit 1; done`
Expected: 17 × `Test OK`; host tests 19 passed.

- [ ] **Step 5: Commit**

```bash
git add examples embassy-ra/README.md
git commit -m "examples/ra8m2: two-core blinky over ipc; embassy-ra readme"
```

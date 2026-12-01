# embassy-ra: an Embassy HAL for Renesas RA, starting with the RA8M2

Status: design, agreed with Kate 2026-12-01. The first project of the Rose SDK program. After it come the Rose SDK
(board crate, app attribute, dual-core start-up), the bootloader (minimal UF2, plus an XIP variant), and All Tapped
Out on Rose.

## Intent

Rose is Skyline's RA8M2 system-on-module: a 1 GHz Cortex-M85 with Helium and a 250 MHz Cortex-M33, 128 MB SDRAM and
64 MB OSPI flash. Embassy is to be **the** SDK for Rose. People building on Rose should get an ordinary Embassy HAL
covering both cores and every peripheral the SoM exposes. Skyline's own products are among those people: All Tapped
Out runs Embassy on both cores, and its audio interrupt calls the C++ engine.

The HAL is for the **Renesas RA family**, aimed at upstream Embassy. It lives in Kate's Embassy fork
(`stellar-aria/embassy`) as `embassy-ra` until it is ready to offer upstream. Only the RA8M2 is implemented and tested
at first. The register layer is generated for any RA part, and the drivers are written per Renesas peripheral block,
so other RA8 parts cost little later.

## Goals

1. `embassy-ra` with the version 1 scope below, on both RA8M2 cores, tested on an EK-RA8M2.
2. A generated register crate covering every RA part whose SVD we ingest. The RA8M2 is complete first.
3. A dual-core model that fits the rest of Embassy:
   - one binary and one executor per core;
   - `init_primary` on the M85 and `init_secondary` on the M33, the way `embassy-stm32` handles the dual-core H7;
   - each peripheral owned by exactly one core.
4. Licensed MIT OR Apache-2.0, like Embassy, so Rose products and third-party Rose apps carry no copyleft obligation.

## Non-goals (version 1)

- Ethernet, graphics (GLCDC/DRW), crypto (RSIP), low-power modes beyond what the executor needs, CAN, SD/MMC.
- Implementing parts other than the RA8M2. The generator covers them; the drivers wait until someone needs one.
- Upstreaming within this project. The code is shaped for it, and offering it is a later step.
- Board support. Rose's pin map, `#[rose::app]` and the shared-memory placement belong to the Rose SDK project.

## Anti-goals

- **Any code taken from `ra-hal` or `ra-metapac`** (sourcehut `~az1`, LGPL-3.0-or-later). Kate chose a fresh HAL
  precisely to keep the LGPL out. Don't read their source while building this; work from Renesas's manuals, Renesas's
  SVD and pack data, and Embassy's own HALs.
- A HAL whose dual-core story only works for ATO. It must suit a Rose user who puts different work on each core.
- Blocking or allocating in the audio path's drivers (SSIE, DMA). ATO's audio interrupt calls the engine and must not
  wait on the HAL.

## Approaches considered

| Approach | Trade-off | Outcome |
|---|---|---|
| Fork `ra-hal`, offer RA8M2 upstream | Fastest: its development branch already has the RA8P1, the RA8M2's dual-core sibling. But it is LGPL-3.0, and every statically linked Rose product and app would have to allow relinking | Rejected (licence) |
| Fork `ra-hal`, stay separate | Same licence, plus merging upstream changes by hand forever | Rejected |
| **New MIT/Apache HAL, Embassy-style, generated registers** | The most work; written fresh | **Chosen** (Kate) |

Scope of the new HAL:

| Scope | Trade-off | Outcome |
|---|---|---|
| **RA family, aimed upstream; RA8M2 first** | Some generality up front | **Chosen** (Kate) |
| RA8M2-only, for Rose | Quicker, but a closed island | Rejected |

## Decided

- **Name and home:** `embassy-ra` in the Embassy fork (Kate).
- **Licence:** MIT OR Apache-2.0 (Kate).
- **Registers:** generated from Renesas SVD, in the style of `stm32-data` / `stm32-metapac` (Kate). The pieces:
  - A data repository holds SVD ingestion, patches and per-chip metadata.
  - A generated `metapac` crate is what `embassy-ra` depends on.
  - **My call on names:** `ra-data` for the data, `ra-data-generated` for its output, and **`renesas-ra-metapac`** for
    the crate, because `ra-metapac` is already taken on crates.io by the LGPL project.
- **First chip and board:** the RA8M2 (R7KA8M2JFLCAC, chip version A) on the EK-RA8M2. The board is plugged into
  Kate's machine over the on-board J-Link, and Claude may run tests on it.
- **Dual core:**
  - The M85 is the boot core. It runs `init_primary`, then starts the M33 through `CPU1ACTCSR`.
  - The M33 runs `init_secondary`.
  - Shared HAL state lives in a fixed section both images agree on.
  - Inter-core notification uses the RA8M2's IPC interrupts.
- **TrustZone (Kate):** version 1 runs everything **Secure**, with no attribution split. The generated register crate
  still carries both the Secure and Non-secure address aliases, so a Non-secure split (Rose apps running Non-secure)
  can come later without regenerating it.
- **Peripheral ownership (Kate): a runtime claim.**
  - Both cores' `init` return a `Peripherals`.
  - Taking a peripheral records the claim in the shared HAL state, and a claim from the other core fails.
  - The same rule hands out each core's ICU/IELSR event slots and DMA channels.
  - The split is the app's choice; nothing in the HAL assumes ATO's split.
- **M33 start-up boundary (my call):**
  - The HAL provides `start_secondary(vector_address)`; `init_primary` never starts the M33 by itself.
  - Where the M33 image lives, and who copies it there, belongs to the Rose SDK and the bootloader.
  - The HAL ships linker fragments per core, and its hardware tests load the two ELFs through the `_CPU0` and `_CPU1`
    J-Link devices.
- **Audio-path API (from the conversation):** ATO's engine runs in the audio DMA interrupt, and Embassy does not sit
  between the DMA and the engine.
  - SSIE + DMA therefore has a first-class **interrupt-level API**: raw ping-pong buffer halves and a user handler
    called from the half and complete interrupts.
  - This is beside the usual async ring buffer, not an afterthought to it.
- **Data repository and publishing (my call):**
  - `ra-data` is its own repository under `stellar-aria`, and `embassy-ra` uses it as a git dependency until upstreaming.
  - The crates.io name gets claimed when we publish.
  - **Register source (Kate, 2026-12-01):** the RA8M2 SVD (`SVD/R7KA8M2AD.svd` in RA_DFP 6.7.0, one file for every
    RA8M2 part). The generated crate is published. Its licence text limits use to Renesas products, and the crate only
    runs on RA parts.
    - FSP's BSD-3 CMSIS headers (`R7KA8M2JF_core0/1.h`) were the cleaner-licensed alternative. They stay available if
      that reading is ever challenged.
- **Version 1 scope (Kate confirmed):**

| Area | Drivers |
|---|---|
| Core | clocks; reset and module stop; pin muxing (PFS) and GPIO; per-core interrupt routing (ICU/IELSR); a time driver on a GPT or AGT timer per core; caches and MPU; watchdog |
| Memory | SDRAM controller; OSPI (memory-mapped reads and XIP, program/erase) |
| Audio | SSIE (I²S and TDM) with DMA |
| Panel | IIC (I²C), SPI, ADC |
| Data | DMAC and DTC; USB device, full-speed first, then high-speed |

## Known facts the builder needs (verified 2026-12-01)

From the RA8M2 User's Manual r01uh1066ej0130 rev 1.30 and a bare-metal bench that runs at 1 GHz on the EK-RA8M2
(`all_tapped_out/bench/ra8m2/main.cpp`, commit 61f41ee).

**Clock and voltage**
- Bring-up order is Table 9.7:
  1. Unlock PRCR (PRC0 + PRC1).
  2. Start the main oscillator. On the EK-RA8M2 the crystal is 24 MHz, and MOMCR bit 4 must be written 1.
  3. Set the waits: SRAMWTSC = 1 above ICLK 125 MHz (the register is protected by SRAMPRCR), and MRCFREQ / MREFREQ
     for the MRAM, each a keyed 32-bit write followed by a read-back.
  4. Raise the voltage: VSCR = VSCR_1, then wait for VSCMTSF to clear. VSCR_2, the reset value, caps CPUCLK0 at 600 MHz.
  5. Start PLL1: PLLCCR at offset 0xAC, 32-bit, 9-bit PLLMUL. MOSC/3 × 250 gives 2 GHz, and P/2 gives 1 GHz.
  6. Set the dividers. SCKDIVCR2 is 16-bit: CPUCK0, CPUCK1 and MRICK, with bits 11:8 equal to MRICK.
  7. Switch with SCKSCR = 5, then wait 30 µs.
- **No CM85 cache or TCM access during the voltage transition.** On chip version A, MSCR.ICACTIVE/DCACTIVE must also be
  cleared (Table 1.1). So clocks come up before the caches are enabled.

**Memory map**
- **SRAM:** 1664 KB user SRAM from 0x2200_0000, in four banks (SRAM0, SRAM1, SRAM2 at 512 KB each, SRAM3 at 128 KB),
  each with its own bus slave port.
- **M85 TCM:** ITCM 128 KB at 0x0, DTCM 128 KB at 0x2000_0000. The manual doesn't say the TCM is ECC-initialised
  (OFS1.INITECCEN), so zero it before reading.
- **M33 TCM:** 64 KB + 64 KB at 0x2A00_0000.
- **MRAM:** 1 MB at 0x0200_0000.
- **External:** SDRAM at 0x6800_0000; OSPI0 at 0x8000_0000.

**Cores and caches**
- The M85 has 16 KB I-cache and 16 KB D-cache.
- The M33 is power-gated until CPU0 writes CPU1ACTCSR (0x4000_F064, ACT bit 7). The FSBL doesn't run with a blank
  OFS.
- J-Link device names: `R7KA8M2JF_CPU0` (M85) and `R7KA8M2JF_CPU1` (M33).

**Performance:** with the C++ engine's state and stack in DTCM, ATO's worst block is 56 % of its 1 GHz budget. DTCM
placement is a linker and Rose SDK matter, but the HAL must not need DTCM for itself on the M85.

## Left to the builder

- **The data pipeline's internals:**
  - where the SVD comes from (the Renesas RA DFP pack), and checking its licence before committing generated output;
  - patch format;
  - how peripheral versions are named across RA parts;
  - the source of the pin-function tables. SVD doesn't carry the PFS function map; candidates are the pack's MCU data
    files or the manual's tables, and their licence needs checking the same way.
- **Driver APIs** (apart from the audio path above): follow Embassy conventions (`embassy-stm32`, `embassy-rp`): async and blocking variants, and
  `embedded-hal` 1.0 and `embedded-hal-async` traits.
- **Interrupt ownership across cores:** each core has its own NVIC, and the ICU event-link registers map events to
  each core's interrupts. Find the RA8M2's arrangement in the manual.
- **Which time-driver timer each core uses by default.**
- **Hardware tests:**
  - On the EK-RA8M2 through J-Link (or probe-rs, if it gains an RA8M2 target), following Embassy's `tests/` pattern.
  - The EK-RA8M2 has no codec, so SSIE is tested as TX → RX loopback with a jumper. That's my call; a Pmod I²S codec
    can come later.
  - The EK-RA8M2 has no SDRAM fitted (BOM). SDRAM is tested once Rose hardware or another board with SDRAM exists;
    until then the driver is reviewed against the manual.
- **Milestone order:** my proposal is:
  1. Generator + RA8M2 metapac; blinky on the M85 at 1 GHz with the time driver.
  2. M33 start-up (`start_secondary`), `init_secondary`, the runtime claim, IPC.
  3. GPIO/PFS, IIC, SPI, ADC, DMAC/DTC.
  4. SSIE with DMA (loopback).
  5. OSPI (XIP and program/erase).
  6. USB full-speed, then high-speed.
  7. SDRAM (on hardware that has it).

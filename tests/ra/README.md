# embassy-ra hardware tests

Hardware-in-the-loop tests for `embassy-ra` on an EK-RA8M2 (R7KA8M2JFLCAC). Every test is a binary in `src/bin/`,
linked to run from SRAM (`../link_ram_cortex_m.x`, `memory.x`) on the Cortex-M85.

## Runner

`probe-rs run` (probe-rs 0.31), through the board's on-board J-Link (J-Link-OB-RA4M2), with the hand-written target
description `R7KA8M2JF.yaml`. The probe selector in `.cargo/config.toml` names the board's J-Link serial; change it for
another board.

```sh
cargo run --release --bin hello
```

A test passes when it logs `Test OK` and exits through semihosting (`embassy_ra_tests::pass()`), which makes
`probe-rs run` exit 0. A panic ends in a plain breakpoint, which `probe-rs run` reports as a failure (exit 1).

The target description lists only the M85: the M33 is power-gated until `CPU1ACTCSR.ACT` is set, and probe-rs fails to
attach while its access port is listed.

## Dual-core tests

A dual-core test has an M85 half here and an M33 half of the same name in `../ra-m33`. Run it with:

```sh
./run-dual.sh dual_hello
```

`run-dual.sh` builds the M33 half, loads it into SRAM at 0x2210_0000 with `probe-rs download` through the M85's access
port (the M33's own port can't be reached until the M33 is powered), then runs the M85 half here, which starts the M33.
SRAM keeps the M33 image across the M85 run's reset. The M85 half logs and asserts; the M33 half reports through the
mailbox in `../ra-mailbox` (0x2218_1000), including its panic location.

Memory map: M85 image 0x2200_0000 (1024K), M33 image 0x2210_0000 (512K), `SHARED` 0x2218_0000 (4K, the HAL's shared
state), `MAILBOX` 0x2218_1000 (4K).

## Board-specific tests

- **USB:** `./run-usb.sh <firmware> <check set>` (`usb_fs`, `usb_fs_ep0_8`, `usb_hs`, `usb_hs_fs`), with the host tool
  in `../ra-usb-host` and the J11 / J7 cables plugged into the test PC.
- **SDRAM, Rose only:** `sdram_rose` checks the memory on Rose (two IS42S16320F-7, 128 MiB, Rose's pins). The EK-RA8M2
  has no SDRAM, so it's built but not run here (and a full-suite run skips it); `sdram_controller` covers the
  controller on the EK. On Rose: `cargo run --release --bin sdram_rose` with Rose's probe selector.

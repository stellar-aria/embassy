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

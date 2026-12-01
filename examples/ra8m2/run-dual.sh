#!/usr/bin/env bash
# Run a two-core example: build the M33 bin in ../ra8m2-m33, load it into SRAM through the M85's
# access port, then run the M85 bin here, which starts the M33.
#
#   ./run-dual.sh <m85-bin> <m33-bin>
set -euo pipefail
cd "$(dirname "$0")"
probe=${PROBE_RS_PROBE:-1366:1024:001082214826}

(cd ../ra8m2-m33 && cargo build -q --release --bin "$2")
probe-rs download --chip-description-path ../../tests/ra/R7KA8M2JF.yaml --chip R7KA8M2JF --protocol swd \
    --probe "$probe" "../ra8m2-m33/target/thumbv8m.main-none-eabihf/release/$2"
cargo run -q --release --bin "$1"

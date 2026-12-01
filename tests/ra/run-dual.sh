#!/usr/bin/env bash
# Run a dual-core hardware test: build the M33 half (tests/ra-m33), download it into SRAM through
# the M85's access port, then build and run the M85 half here, which starts the M33.
#
#   ./run-dual.sh <test-name> [<m33-bin-name>]
#
# The M33 half is a bin of the same name in tests/ra-m33 unless named. Exits with the M85
# run's status.
set -euo pipefail
cd "$(dirname "$0")"

name=$1
m33=${2:-$1}
probe=${PROBE_RS_PROBE:-1366:1024:001082214826}

(cd ../ra-m33 && cargo build -q --release --bin "$m33")
probe-rs download --chip-description-path R7KA8M2JF.yaml --chip R7KA8M2JF --protocol swd --probe "$probe" \
    "../ra-m33/target/thumbv8m.main-none-eabihf/release/$m33"
cargo run -q --release --bin "$name"

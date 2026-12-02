#!/bin/sh
# Run firmware test $1 on the EK-RA8M2 and host check set $2 (tests/ra-usb-host) against it; pass
# only if both pass. The firmware ends once the host sends "done".
set -u
fw=$1
checks=${2:-$1}
cargo build -q --release --bin "$fw" || exit 1
(cd ../ra-usb-host && cargo build -q --release --target x86_64-unknown-linux-gnu) || exit 1
log=$(mktemp)
timeout 120 cargo run -q --release --bin "$fw" > "$log" 2>&1 &
fw_pid=$!
# The board keeps running the previous firmware (still enumerated) until probe-rs flashes and
# starts this one: wait for this firmware's first log line before the host looks for the device.
i=0
until grep -q -E '\[(INFO|DEBUG|TRACE) *\]' "$log" 2>/dev/null; do
    i=$((i + 1))
    if [ $i -gt 600 ] || ! kill -0 $fw_pid 2>/dev/null; then echo "firmware didn't start"; cat "$log"; exit 1; fi
    sleep 0.1
done
../ra-usb-host/target/x86_64-unknown-linux-gnu/release/ra-usb-host "$checks"
host=$?
wait $fw_pid
fwrc=$?
grep -E 'INFO|WARN|ERROR|panicked' "$log" | grep -v defmt-1 | cut -c1-200
grep -q 'Test OK' "$log" && fwok=0 || fwok=1
# The whole log (trace included) stays in target/usb-last.log for a look after a failure.
cp "$log" target/usb-last.log 2>/dev/null; rm -f "$log"
if [ $host -eq 0 ] && [ $fwok -eq 0 ]; then echo "usb test $fw/$checks: OK"; exit 0; fi
echo "usb test $fw/$checks: FAILED (host $host, firmware rc $fwrc)"; exit 1

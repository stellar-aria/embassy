#!/bin/sh
# List hand-written register access in embassy-ra: bit-constant definitions, raw `.0` register
# values (a PAC register constructor inside write_value, `.0 & x`), register addresses computed by
# hand, and volatile accesses. Builders write `let mut v = R(0)` and set fields, which isn't flagged. (A binary field code,
# `const X: u8 = 0b10`, is a value for a PAC setter and isn't flagged; single-bit and hex masks are.) Registers go through the
# PAC's typed fields; what can't (Arm core registers, flash-resident data, memory windows,
# buffers) is marked on its line with `raw-reg: <reason>`, or for a whole file with a
# `//! raw-reg-file: <reason>` line in its module doc (the first 15 lines).
#
# Usage: scripts/raw-regs.sh [FILE...] (default: every src/**/*.rs). Prints `file:line: text` for
# each site and exits 1 if there are any, 0 if none.
cd "$(dirname "$0")/.." || exit 2
[ $# -eq 0 ] && set -- $(find src -name '*.rs' | sort)
pattern='const [A-Z0-9_]+: u(8|16|32) = (1 <<|0x)|\.0 (\||&)?=|\.0 (&|\|) |read\(\)\.0|write_value\([^)]*regs::[A-Z][A-Za-z0-9]*\(|write_value\([^)]*\((!|0x|[A-Z_]{2,})|as \*(const|mut) u(8|16|32)|as_ptr\(\) as usize \+|read_volatile|write_volatile'
found=0
for f in "$@"; do
    [ -f "$f" ] || { echo "raw-regs.sh: no file $f" >&2; exit 2; }
    # A whole-file exception only in the module doc at the top.
    head -n 15 "$f" | grep -q '^//!.*raw-reg-file:' && continue
    if grep -nE "$pattern" "$f" | grep -v 'raw-reg:' | sed "s|^|$f:|" | grep .; then
        found=1
    fi
done
exit $found

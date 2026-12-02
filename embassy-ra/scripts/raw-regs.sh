#!/bin/sh
# List hand-written register access in embassy-ra: bit-constant definitions, raw `.0` register
# values, register addresses computed by hand, and volatile accesses. (A binary field code,
# `const X: u8 = 0b10`, is a value for a PAC setter and isn't flagged; single-bit and hex masks are.) Registers go through the
# PAC's typed fields; what can't (Arm core registers, flash-resident data, memory windows,
# buffers) is marked on its line with `raw-reg: <reason>`, or for a whole file with a
# `raw-reg-file: <reason>` comment anywhere in it.
#
# Usage: scripts/raw-regs.sh [FILE...] (default: every src/**/*.rs). Prints `file:line: text` for
# each site and exits 1 if there are any, 0 if none.
cd "$(dirname "$0")/.." || exit 2
[ $# -eq 0 ] && set -- $(find src -name '*.rs' | sort)
pattern='const [A-Z0-9_]+: u(8|16|32) = (1 <<|0x)|\.0 (\||&)?=|read\(\)\.0|write_value\([^)]*\((!|0x|[A-Z_]{2,})|as \*(const|mut) u(8|16|32)|as_ptr\(\) as usize \+|read_volatile|write_volatile'
found=0
for f in "$@"; do
    [ -f "$f" ] || { echo "raw-regs.sh: no file $f" >&2; exit 2; }
    grep -q 'raw-reg-file:' "$f" && continue
    if grep -nE "$pattern" "$f" | grep -v 'raw-reg:' | sed "s|^|$f:|" | grep .; then
        found=1
    fi
done
exit $found

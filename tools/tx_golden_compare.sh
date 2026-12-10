#!/usr/bin/env bash
# Compare the transmitter of two builds (docs/ARCHITECTURE_PLAN.md N1): a behaviour-neutral TX
# change leaves every manifest line identical, hashes included. Run both on ONE machine (float
# results differ across compilers and math libraries). ULTRA_* switches are cleared.
#   tools/tx_golden_compare.sh OLD/build/tx_golden NEW/build/tx_golden [OUT_DIR]
set -euo pipefail
old_bin=$1
new_bin=$2
out=${3:-$(mktemp -d)}
mkdir -p "$out"
clean_env() { env $(env | awk -F= '/^ULTRA_/{print "-u " $1}') "$@"; }
clean_env "$old_bin" > "$out/old.txt"
clean_env "$new_bin" > "$out/new.txt"
if diff -u "$out/old.txt" "$out/new.txt" > "$out/diff.txt"; then
    echo "TX IDENTICAL ($(wc -l < "$out/old.txt" | tr -d ' ') cases) -> $out"
else
    echo "TX CHANGED: $(grep -c '^+[a-z]' "$out/diff.txt" || true) case lines differ -> $out/diff.txt"
    exit 1
fi

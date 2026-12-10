#!/usr/bin/env bash
# Records the engine-trace fixtures (tests/fixtures/engine_trace/*.uetr, N2): five GUI-gate sessions
# with --engine-trace, each station's trace kept. CTest EngineTraceFixture_<name> replays each one
# against the build and fails on the first record that moved.
#
# A change that moves the protocol engine's behaviour on purpose re-records them here, in the same
# commit, with the reason in its message. Run on an idle machine: the gate is real time.
#   tools/make_engine_trace_fixtures.sh [WORK_DIR]
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
WORK="${1:-$(mktemp -d)}"
DEST="$ROOT/tests/fixtures/engine_trace"
mkdir -p "$WORK" "$DEST"

run() {
  local name="$1"; shift
  rm -rf "${WORK:?}/$name"
  "$ROOT/tools/gui_qso_scenario.sh" --engine-trace --out "$WORK/$name" "$@" > "$WORK/$name.log" 2>&1 || true
  if ! grep -q '^RESULT=PASS' "$WORK/$name/summary.env" 2>/dev/null; then
    echo "$name: the gate did not pass (see $WORK/$name.log); fixtures left as they were" >&2
    exit 1
  fi
  for station in alpha bravo; do
    cp "$WORK/$name/$station.uetr" "$DEST/${name}_${station}.uetr"
  done
  echo "$name: $(grep '^GOODPUT_BPS=' "$WORK/$name/summary.env")"
}

# Wideband clean (rate climb), wideband fading near the OFDM floor, a dip across the follow's
# 60 s patience (down to MC-DPSK and back), the 16-FSK floor, and a steady 500 Hz session (the
# dense-rung climb over the EVM window).
run awgn20    --channel awgn --snr-db 20 --seed 42 --file-kb 4
run good5     --channel good --snr-db 5  --seed 42 --file-kb 2
run dip       --channel good --seed 42 --file-kb 6 --snr-profile 0:15,30:15,32:-4,110:-4,112:15
run floor     --channel awgn --snr-db -10 --seed 42 --file-kb 1
run narrow500 --channel awgn --snr-db 20 --seed 42 --file-kb 4 --bandwidth 500
echo "fixtures in $DEST"

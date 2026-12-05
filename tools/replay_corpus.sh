#!/usr/bin/env bash
#
# replay_corpus.sh - decode a corpus of recorded gate sessions through ultra_replay and fingerprint
# what the decoder produced, so two builds can be shown to decode the same audio identically.
#
# A GUI gate run is real time and not bit-reproducible on fading channels (thread scheduling moves
# where each decode starts), so a refactor cannot be proven behaviour-neutral by rerunning the
# gate. Replay can: ultra_replay feeds a bundle's recorded RX audio through StreamingDecoder in
# fixed 960-sample blocks on one thread, as fast as the CPU allows. See docs/REPLAY_CORPUS.md.
#
#   tools/replay_corpus.sh [--build DIR] [--corpus DIR] [--out DIR] [-j N]
#       Replay every CORPUS/<case>/<station>.zip with BUILD/ultra_replay --json and write one
#       normalized fingerprint per bundle, OUT/<case>/<station>.fp: the decoded frame sequence in
#       decode order - waveform/modulation/rate, frame type, sequence, CRC-ok, burst group and
#       member, codeword counts, sizes, FNV-1a 64 payload hash. No timing, SNR, CFO or other
#       float fields.
#       Defaults: --build build, --corpus ~/Projects/ultra-replay-corpus,
#                 --out replay_fp_<build commit>, -j 2 (each replay is CPU-bound; runs niced).
#
#   tools/replay_corpus.sh --compare DIR_A DIR_B
#       Diff two fingerprint sets; exit 1 on any difference (a missing bundle counts).
#
#   tools/replay_corpus.sh --record [--corpus DIR] [--runs DIR] [--case NAME]... [--list]
#       (Re)record corpus cases: run tools/gui_qso_scenario.sh --record per case (one at a time,
#       --exit-after 900; the gate's raw output goes to --runs, default $TMPDIR/ultra_replay_runs)
#       and bundle each station with tools/make_replay_bundle.sh into
#       CORPUS/<case>/{alpha,bravo}.zip + summary.env + case.cmd + gate.log. Re-record after any
#       wire-format change: older audio no longer decodes on a newer build.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD="$ROOT/build"
CORPUS="${ULTRA_REPLAY_CORPUS:-$HOME/Projects/ultra-replay-corpus}"
OUT=""
RUNS="${TMPDIR:-/tmp}/ultra_replay_runs"
JOBS=2
MODE="fingerprint"
CMP_A=""
CMP_B=""
CASES=()

usage() {
  awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "$0"
}

# name | extra environment | gate arguments (the gate's defaults otherwise: hardware TX model,
# half-duplex radios, seed 42). Cases cover each waveform family's acquisition and decode paths.
CASE_TABLE='
wb_awgn20_cfo7|-|--channel awgn --snr-db 20 --cfo-hz 7.3 --file-kb 2
wb_awgn3|-|--channel awgn --snr-db 3 --file-kb 2
wb_good20_cfo7|-|--channel good --snr-db 20 --cfo-hz 7.3 --file-kb 4
wb_good10_cfo7|-|--channel good --snr-db 10 --cfo-hz 7.3 --file-kb 2
wb_good5|-|--channel good --snr-db 5 --file-kb 2
wb_moderate15|-|--channel moderate --snr-db 15 --file-kb 2
wb_poor15|-|--channel poor --snr-db 15 --file-kb 2
wb_dip0|-|--channel awgn --snr-profile 0:20,20:20,21:0,51:0,52:20 --file-kb 4
mc_awgn-5|-|--channel awgn --snr-db -5 --file-kb 1
mc_good-3_cfo7|-|--channel good --snr-db -3 --cfo-hz 7.3 --file-kb 1
nb_awgn20_cfo7|ULTRA_FORCE_WAVEFORM=OFDM_NARROW|--channel awgn --snr-db 20 --cfo-hz 7.3 --rx-filter 1250-1750 --file-kb 2
nb_awgn0|ULTRA_FORCE_WAVEFORM=OFDM_NARROW|--channel awgn --snr-db 0 --rx-filter 1250-1750 --file-kb 2
nb_good10|ULTRA_FORCE_WAVEFORM=OFDM_NARROW|--channel good --snr-db 10 --rx-filter 1250-1750 --file-kb 2
nb_moderate20|ULTRA_FORCE_WAVEFORM=OFDM_NARROW|--channel moderate --snr-db 20 --rx-filter 1250-1750 --file-kb 2
'

while [[ $# -gt 0 ]]; do
  case "$1" in
    --build) BUILD="$2"; shift 2 ;;
    --corpus) CORPUS="$2"; shift 2 ;;
    --out) OUT="$2"; shift 2 ;;
    --runs) RUNS="$2"; shift 2 ;;
    -j) JOBS="$2"; shift 2 ;;
    --compare) MODE="compare"; CMP_A="${2:-}"; CMP_B="${3:-}"; shift 3 || { usage >&2; exit 2; } ;;
    --record) MODE="record"; shift ;;
    --case) CASES+=("$2"); shift 2 ;;
    --list) printf '%s\n' "$CASE_TABLE" | sed '/^$/d'; exit 0 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

# ---------------------------------------------------------------------------------------------
if [[ "$MODE" == "compare" ]]; then
  [[ -d "$CMP_A" && -d "$CMP_B" ]] || { echo "--compare needs two fingerprint directories" >&2; exit 2; }
  status=0
  list_a="$(cd "$CMP_A" && find . -name '*.fp' | sort)"
  list_b="$(cd "$CMP_B" && find . -name '*.fp' | sort)"
  if [[ -z "$list_a" ]]; then echo "no fingerprints in $CMP_A" >&2; exit 2; fi
  while IFS= read -r fp; do
    [[ -n "$fp" ]] || continue
    name="${fp#./}"
    if [[ ! -f "$CMP_B/$name" ]]; then
      echo "MISSING  $name (only in $CMP_A)"; status=1; continue
    fi
    if cmp -s "$CMP_A/$name" "$CMP_B/$name"; then
      echo "SAME     $name ($(grep -vc '^#' "$CMP_A/$name") frames)"
    else
      echo "DIFF     $name"
      # diff exits 1 on a difference; under pipefail + set -e that would end the comparison at
      # the first DIFF bundle and leave the bundles after it uncompared.
      { diff -U1 "$CMP_A/$name" "$CMP_B/$name" || true; } | sed -n '3,14p' | sed 's/^/           /'
      status=1
    fi
  done <<< "$list_a"
  while IFS= read -r fp; do
    [[ -n "$fp" ]] || continue
    name="${fp#./}"
    [[ -f "$CMP_A/$name" ]] || { echo "MISSING  $name (only in $CMP_B)"; status=1; }
  done <<< "$list_b"
  if [[ "$status" -eq 0 ]]; then
    echo "IDENTICAL: every bundle decodes to the same frame sequence"
  else
    echo "DIFFERENT: the builds decode the corpus differently"
  fi
  exit "$status"
fi

# ---------------------------------------------------------------------------------------------
if [[ "$MODE" == "record" ]]; then
  mkdir -p "$CORPUS"
  printf '%s\n' "$CASE_TABLE" | sed '/^$/d' | while IFS='|' read -r name env args; do
    if [[ ${#CASES[@]} -gt 0 ]]; then
      wanted=0
      for c in "${CASES[@]}"; do [[ "$c" == "$name" ]] && wanted=1; done
      [[ "$wanted" -eq 1 ]] || continue
    fi
    run="$RUNS/$name"
    dest="$CORPUS/$name"
    mkdir -p "$run" "$dest"
    echo "=== $name: ${env/#-/} tools/gui_qso_scenario.sh $args --record --exit-after 900"
    # shellcheck disable=SC2086
    if [[ "$env" == "-" ]]; then
      "$ROOT/tools/gui_qso_scenario.sh" $args --record --exit-after 900 --out "$run" \
        >"$dest/gate.log" 2>&1 || true
    else
      env $env "$ROOT/tools/gui_qso_scenario.sh" $args --record --exit-after 900 --out "$run" \
        >"$dest/gate.log" 2>&1 || true
    fi
    # The gate's exit trap stops the stations; each writes its -rec audio as it exits.
    for _ in $(seq 1 120); do
      pgrep -f "$ROOT/build/ultra_[g]ui" >/dev/null || break
      sleep 1
    done
    printf '%s\n' "${env/#-/} tools/gui_qso_scenario.sh $args --record --exit-after 900" >"$dest/case.cmd"
    git -C "$ROOT" rev-parse HEAD >>"$dest/case.cmd" 2>/dev/null || true
    "$ROOT/tools/make_replay_bundle.sh" "$run" --dest "$dest" || echo "BUNDLE FAILED: $name"
    grep -E '^(RESULT|REASON|ACTUAL_DATA_MODE|GOODPUT_BPS|ELAPSED_SEC)=' "$dest/summary.env" | tr '\n' ' '
    echo
  done
  exit 0
fi

# ---------------------------------------------------------------------------------------------
REPLAY="$BUILD/ultra_replay"
[[ -x "$REPLAY" ]] || { echo "no ultra_replay in $BUILD (cmake --build $BUILD --target ultra_replay)" >&2; exit 2; }
[[ -d "$CORPUS" ]] || { echo "no corpus at $CORPUS (tools/replay_corpus.sh --record)" >&2; exit 2; }
BUILD_ID="$("$REPLAY" --version 2>/dev/null | sed -n 's/.*commit=\([^ ]*\) dirty=\([^ ]*\).*/\1 dirty=\2/p' || true)"
if [[ -z "$OUT" ]]; then
  OUT="replay_fp_$(printf '%s' "${BUILD_ID:-unknown}" | sed 's/ dirty=true/-dirty/; s/ dirty=false//')"
fi
mkdir -p "$OUT"

BUNDLES="$(cd "$CORPUS" && find . -mindepth 2 -maxdepth 2 -name '*.zip' | sed 's|^\./||' | sort)"
[[ -n "$BUNDLES" ]] || { echo "no bundles under $CORPUS" >&2; exit 2; }
{
  echo "ultra_replay=$REPLAY"
  echo "build=${BUILD_ID:-unknown}"
  echo "corpus=$CORPUS"
} >"$OUT/BUILD"

replay_one() {
  local rel="$1" case station json log fp
  case="$(dirname "$rel")"
  station="$(basename "$rel" .zip)"
  mkdir -p "$OUT/$case"
  json="$OUT/$case/$station.json"
  log="$OUT/$case/$station.replay.log"
  fp="$OUT/$case/$station.fp"
  if ! nice -n 10 "$REPLAY" --bundle "$CORPUS/$rel" --json "$json" >"$log" 2>&1; then
    printf '# bundle=%s ultra_replay FAILED (see %s)\n' "$case/$station" "$log" >"$fp"
    echo "FAIL   $case/$station"
    return 0
  fi
  python3 -I - "$json" "$case/$station" >"$fp" <<'PY'
import json
import sys

path, name = sys.argv[1], sys.argv[2]
with open(path, encoding="utf-8") as f:
    report = json.load(f)
frames = report.get("replay_frames", [])
ok = sum(1 for fr in frames if fr.get("outcome") == "frame.rx")
print(f"# bundle={name} frames={len(frames)} ok={ok} failed={len(frames) - ok}")
print("# idx\tmode\ttype\tseq\tcrc\tburst(group/member)\tcw(total/ok/failed)\tbytes\t"
      "payload_len\tpayload_fnv1a64")


def val(v):
    return "-" if v is None or v == "" or v == -1 else str(v)


for i, fr in enumerate(frames):
    print("\t".join([
        str(i),
        fr.get("mode", ""),
        val(fr.get("frame_type")),
        val(fr.get("seq")),
        "ok" if fr.get("outcome") == "frame.rx" else "FAIL",
        f"{val(fr.get('burst_group'))}/{val(fr.get('burst_index'))}",
        f"{val(fr.get('total_cw'))}/{val(fr.get('cw_ok'))}/{val(fr.get('cw_failed'))}",
        val(fr.get("frame_bytes")),
        val(fr.get("payload_len")),
        val(fr.get("payload_hash")),
    ]))
PY
  echo "done   $case/$station: $(head -1 "$fp" | sed 's/^# bundle=[^ ]* //')"
}
export -f replay_one
export OUT CORPUS REPLAY

echo "replaying $(printf '%s\n' "$BUNDLES" | wc -l | tr -d ' ') bundles from $CORPUS with $REPLAY (-j $JOBS) -> $OUT"
printf '%s\n' "$BUNDLES" | xargs -P "$JOBS" -I{} bash -c 'replay_one "$@"' _ {}
echo "fingerprints: $OUT"

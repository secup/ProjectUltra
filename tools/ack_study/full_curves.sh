#!/usr/bin/env bash
# The ACK study's full curves, 200 ACKs a point on seeds 56801-57000 (docs/study/bottom_rung/ACK.md
# section 8). Meant for a desktop: every run uses --jobs JOBS (default 8).
#
#   tools/ack_study/full_curves.sh BINARY OUT_DIR [JOBS]
#
# BINARY: the built ack_study (build/tools/ack_study, or build/tools/Release/ack_study.exe).
# Each run writes OUT_DIR/<tag>.txt (one row per SNR point) and OUT_DIR/<tag>.log (one row per
# scheduled ACK, misses included). A run whose .txt already holds every point at 200 ACKs is
# skipped, so the script resumes. At the end every expected file is checked (exists, every point
# present, 200 ACKs each); anything missing is listed and the exit status is 1.
set -u
BIN=${1:?binary}
OUT=${2:?output directory}
JOBS=${3:-8}
TRIALS=200
SEED0=56801
mkdir -p "$OUT"

PLAN=$(mktemp)
trap 'rm -f "$PLAN"' EXIT
# tag|mode|snr list|wave and channel arguments
add() { echo "$1|$2|$3|$4" >> "$PLAN"; }

DSSS="--wave dsss --candidates 1 --passes 1"
DSSS43="--wave dsss --candidates 4 --passes 3"
for ch in awgn good moderate poor; do
  case $ch in
    awgn) T="-14,-13,-12,-11,-10,3"; D="-18,-17,-16,-15,-14,-13,3"; S="-15,-14,-13,-12,-11,-10,3"; Q="-13,-12,-11,-10,-9,-8,3" ;;
    good) T="-14,-12,-10,-8,-6,-4,-2,0,5,15"; D="-18,-16,-14,-12,-10,-8,-6,-4,5,15"; S="-16,-14,-12,-10,-8,-6,-4,-2,5,15"; Q="-14,-12,-10,-8,-6,-4,-2,0,5,15" ;;
    *)    T="-14,-12,-10,-8,-6,-4,-2,0,5,15"; D="-18,-16,-14,-12,-10,-8,-6,-4,5,15"; S="-16,-14,-12,-10,-8,-6,-4,-2,5,15"; Q="-14,-12,-10,-8,-6,-4,-2,0,5,15" ;;
  esac
  add "tone_$ch" miss "$T" "--wave tone --channel $ch"
  add "dsss_$ch" miss "$D" "$DSSS --channel $ch"
  add "dsss43_$ch" miss "$D" "$DSSS43 --channel $ch"
  add "tone344_$ch" miss "$T" "--wave tone --air-bits 344 --channel $ch"
  add "dsss192_$ch" miss "$S" "$DSSS --slots 192 --channel $ch"
  add "dsss128_$ch" miss "$Q" "$DSSS --slots 128 --channel $ch"
  add "tone120_$ch" miss "$Q" "--wave tone --air-bits 120 --channel $ch"
done
for w in "tone|--wave tone" "tone344|--wave tone --air-bits 344" "tone120|--wave tone --air-bits 120" \
         "dsss|$DSSS" "dsss43|$DSSS43" "dsss192|$DSSS --slots 192" "dsss128|$DSSS --slots 128"; do
  tag=${w%%|*}; args=${w#*|}
  add "${tag}_noise" noise "0" "$args"
  add "${tag}_mismatch" mismatch "-12,0" "$args --channel awgn"
done

# The rows a .txt must hold: every SNR of its list (noise: one row) with TRIALS ACKs.
missing() {  # tag mode snrs -> prints what is missing, empty when complete
  local f="$OUT/$1.txt" mode=$2 snrs=$3
  [ -f "$f" ] || { echo "no $f"; return; }
  if [ "$mode" = noise ]; then
    awk -v n=$TRIALS '!/^#/ && NF > 2 && $2 == n { ok = 1 } END { if (!ok) print "noise row" }' "$f"
    return
  fi
  local s
  for s in ${snrs//,/ }; do
    awk -v s="$s" -v n=$TRIALS '!/^#/ && NF > 2 && ($1 + 0) == (s + 0) && $2 == n { ok = 1 } END { if (!ok) print "snr " s }' "$f"
  done
}

while IFS='|' read -r tag mode snrs args; do
  if [ -z "$(missing "$tag" "$mode" "$snrs")" ]; then
    echo "skip $tag (complete)"
    continue
  fi
  echo "run $tag"
  rm -f "$OUT/$tag.log"
  # shellcheck disable=SC2086
  "$BIN" "$mode" $args --snr "$snrs" --trials $TRIALS --seed0 $SEED0 --jobs "$JOBS" --log "$OUT/$tag.log" \
    > "$OUT/$tag.txt.part" 2> "$OUT/$tag.err" && mv "$OUT/$tag.txt.part" "$OUT/$tag.txt"
done < "$PLAN"

bad=0
while IFS='|' read -r tag mode snrs args; do
  m=$(missing "$tag" "$mode" "$snrs")
  if [ -n "$m" ]; then
    bad=1
    [ -f "$OUT/$tag.txt.part" ] && echo "FAILED $tag (see $OUT/$tag.err)"
    echo "MISSING $tag: $(echo $m)"
  fi
done < "$PLAN"
if [ $bad -ne 0 ]; then
  echo "incomplete: rerun to resume"
  exit 1
fi
echo "complete: $(wc -l < "$PLAN") runs, every point at $TRIALS ACKs"

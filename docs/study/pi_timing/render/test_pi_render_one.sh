#!/bin/bash
# Runs pi_render_one.sh against stand-in tools (Codex on #358): a decoder that always fails, one
# that fails after a good batch, one that never starts, a throttle flag on the
# last reading, a failing telemetry query, a gap between decode batches and a mismatched render
# must each void the run; the clean case must print VALID and exit 0. Usage:
# test_pi_render_one.sh PARENT_DIR: the cases run in a new directory under it, which only this
# run creates and removes.
set -u
here=$(cd "$(dirname "$0")" && pwd)
parent=$(cd "$1" && pwd) || exit 2
scratch=$(mktemp -d "$parent/pi_render_one.XXXXXX") || exit 2
trap 'rm -rf "$scratch"' EXIT
failures=0
# case: decoder mode, telemetry mode, render mode, expected (VALID or void)
run() {
  local name=$1 decoder=$2 telemetry=$3 render=$4 expected=$5 dir="$scratch/$1"
  mkdir "$dir" "$dir/tools" || exit 2
  cat > "$dir/tools/ofdm_fer" <<EOT
#!/bin/bash
n=\$(cat "$dir/batches" 2>/dev/null || echo 0); echo \$((n + 1)) > "$dir/batches"
case $decoder in
  ok) sleep 1; exit 0 ;;
  fail) exit 2 ;;
  later) [ \$n -ge 1 ] && exit 2; sleep 1; exit 0 ;;
esac
EOT
  cat > "$dir/tools/render_bound" <<EOT
#!/bin/bash
sleep 3
case $render in
  ok) echo "cold/hot pairs that played differently: 0"; exit 0 ;;
  mismatch) echo "cold/hot pairs that played differently: 1"; exit 1 ;;
esac
EOT
  cat > "$dir/tools/vcgencmd" <<EOT
#!/bin/bash
case \$1 in
  measure_temp) echo "temp=50.0'C" ;;
  measure_clock) echo "frequency(0)=2400000000" ;;
  get_throttled)
    case $telemetry in
      ok) echo "throttled=0x0" ;;
      fail) exit 1 ;;
      last) [ -e "$dir/runs/done" ] && echo "throttled=0x50000" || echo "throttled=0x0" ;;
    esac ;;
esac
EOT
  chmod +x "$dir/tools/"*
  local out status
  [ "$decoder" = missing ] && rm "$dir/tools/ofdm_fer"  # no decode ever starts
  out=$(R="$dir" T="$dir/tools" VCGENCMD="$dir/tools/vcgencmd" bash "$here/pi_render_one.sh" 2>&1)
  status=$?
  if { [ "$expected" = VALID ] && [[ "$out" == *VALID* ]] && [ $status -eq 0 ]; } ||
     { [ "$expected" = void ] && [[ "$out" == *void* ]] && [[ "$out" != *VALID* ]] &&
       [ $status -ne 0 ]; }; then
    echo "ok   $name"
  else
    echo "FAIL $name: $out"; failures=$((failures + 1))
  fi
}
run clean ok ok ok VALID
run decoder_always_fails fail ok ok void
run decoder_fails_after_a_batch later ok ok void
run decoder_never_starts missing ok ok void
run throttle_on_the_last_reading ok last ok void
run telemetry_query_fails ok fail ok void
run render_mismatch ok ok mismatch void
# The checker alone on the clean run's directory, its decode log rewritten: a 50 s gap between
# two batches inside the render voids it; the same batches back to back pass.
gap() {  # first batch's end, second batch's start
  local dir="$scratch/gap_$1_$2"
  cp -r "$scratch/clean/runs" "$dir"
  echo "0 5 75" > "$dir/rc.txt"
  printf '0 %s 79001 0\n%s 80 79101 0\n' "$1" "$2" > "$dir/decode.log"
  bash "$here/pi_render_check.sh" "$dir" > "$dir/check.txt" 2>&1
}
if gap 10 60; then echo "FAIL decode_gap: $(cat "$scratch/gap_10_60/check.txt")"; failures=$((failures + 1))
else echo "ok   decode_gap"; fi
if gap 40 40.5; then echo "ok   decode_contiguous"
else echo "FAIL decode_contiguous: $(cat "$scratch/gap_40_40.5/check.txt")"; failures=$((failures + 1)); fi
exit $((failures > 0))

#!/bin/bash
# Runs pi_render_one.sh against stand-in tools (Codex on #358): a decoder that always fails, one
# that fails after a good batch, one that never starts, a throttle flag on the
# last reading, a failing telemetry query, and a mismatched render must each void the run; the
# clean case must print VALID. Usage: test_pi_render_one.sh SCRATCH_DIR
set -u
here=$(cd "$(dirname "$0")" && pwd)
scratch=$1
failures=0
# case: decoder mode, telemetry mode, render mode, expected (VALID or void)
run() {
  local name=$1 decoder=$2 telemetry=$3 render=$4 expected=$5 dir="$scratch/$1"
  rm -rf "$dir"; mkdir -p "$dir/tools"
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
  local out
  [ "$decoder" = missing ] && rm "$dir/tools/ofdm_fer"  # no decode ever starts
  out=$(R="$dir" T="$dir/tools" VCGENCMD="$dir/tools/vcgencmd" bash "$here/pi_render_one.sh" 2>&1)
  if { [ "$expected" = VALID ] && [[ "$out" == *VALID* ]]; } ||
     { [ "$expected" = void ] && [[ "$out" == *void* ]] && [[ "$out" != *VALID* ]]; }; then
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
exit $((failures > 0))

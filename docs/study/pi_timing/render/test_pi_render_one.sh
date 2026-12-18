#!/bin/bash
# Runs pi_render_one.sh against stand-in tools (Codex on #358): a decoder that always fails, one
# that fails after a good batch, one that never starts, a throttle flag on the
# last reading, a failing telemetry query and a mismatched render must each void the run; the
# clean case must print TEST-VALID and exit 0: its 1 s stand-in batches restart several times in
# a 3 s render, so these runs judge under S4B_TEST_LIMITS="100 50". The checker's own cases below,
# on rewritten logs, hold the registered policy: decode gaps and the boundary tick, restarts,
# malformed, reversed or repeated records and malformed readings. Usage:
# test_pi_render_one.sh PARENT_DIR: the cases run in a new directory under it, which only this
# run creates and removes.
set -u
here=$(cd "$(dirname "$0")" && pwd)
parent=$(cd "$1" && pwd) || exit 2
scratch=$(mktemp -d "$parent/pi_render_one.XXXXXX") || exit 2
trap 'rm -rf "$scratch"' EXIT
failures=0
# case: decoder mode, telemetry mode, render mode, expected (VALID, void or void:TEXT)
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
      # The final reading's log cannot be appended to (a directory in its place).
      unwritable) [ -e "$dir/runs/done" ] && rm "$dir/runs/vcgencmd.log" &&
                    mkdir "$dir/runs/vcgencmd.log"; echo "throttled=0x0" ;;
    esac ;;
esac
EOT
  chmod +x "$dir/tools/"*
  local out status
  [ "$decoder" = missing ] && rm "$dir/tools/ofdm_fer"  # no decode ever starts
  out=$(S4B_TEST_LIMITS="100 50" R="$dir" T="$dir/tools" VCGENCMD="$dir/tools/vcgencmd" \
    bash "$here/pi_render_one.sh" 2>&1)
  status=$?
  if { [ "$expected" = VALID ] && [[ "$out" == *TEST-VALID* ]] && [ $status -eq 0 ]; } ||
     { [ "${expected%%:*}" = void ] && [[ "$out" == *void* ]] && [[ "$out" != *VALID* ]] &&
       { [[ $expected != void:* ]] || [[ $out == *"${expected#void:}"* ]]; } &&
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
run final_reading_not_written ok unwritable ok void:"the reading after the run was not written: void"
# The checker alone on a copy of the clean run, one file rewritten: the render [5, 75] and its
# decode log, or a telemetry log.
# expected: VALID, void, or void:TEXT, a refusal that must name TEXT.
check() {  # name, expected, file, content[, VAR=value for the checker[, rc.txt]]
  local dir="$scratch/check_$1" got out status
  cp -r "$scratch/clean/runs" "$dir"
  printf '%b' "${6:-0 5 75\n}" > "$dir/rc.txt"
  printf '0 40 79001 0\n40 80 79101 0\n' > "$dir/decode.log"
  printf '%b' "$4" > "$dir/$3"
  out=$(env ${5:-} bash "$here/pi_render_check.sh" "$dir" 2>&1)
  status=$?
  echo "$out" > "$dir/check.txt"
  if [ $status -eq 0 ] && [ "$(tail -n 1 <<< "$out")" = VALID ]; then got=VALID; else got=void; fi
  if [ "$got" = "${2%%:*}" ] && { [[ $2 != void:* ]] || [[ $out == *"${2#void:}"*void ]]; }; then
    echo "ok   $1: $(tail -n 1 <<< "$out")"
  else echo "FAIL $1: $out"; failures=$((failures + 1)); fi
}
check old_gap_limit_ignored void:"beyond the policy" decode.log '0 40 79001 0\n41.01 240 79101 0\n' MAX_GAP_S=2 '0 5 230\n'
check old_uncovered_limit_ignored void:"beyond the policy" decode.log '0 40 79001 0\n40.71 80 79101 0\n' MAX_UNCOVERED=0.5
check boundary_one_percent VALID decode.log '0 40 79001 0\n40.70 80 79101 0\n'
check boundary_one_percent_later VALID decode.log '100 140 79001 0\n140.70 180 79101 0\n' '' '0 105 175\n'
check boundary_one_tick_over void decode.log '0 40 79001 0\n40.71 80 79101 0\n'
check boundary_one_tick_over_later void decode.log '100 140 79001 0\n140.71 180 79101 0\n' '' '0 105 175\n'
check gap_one_second VALID decode.log '0 40 79001 0\n41 240 79101 0\n' '' '0 5 230\n'
check gap_one_tick_over void decode.log '0 40 79001 0\n41.01 240 79101 0\n' '' '0 5 230\n'
check rc_second_line void rc.txt '0 5 75\n1 5 75\n'
check rc_second_line_unterminated void:"not one record" rc.txt '0 5 75\n1 5 75'
check footer_then_mismatch void out_75601.md 'cold/hot pairs that played differently: 0\ncold/hot pairs that played differently: 1\n'
check decode_back_to_back VALID decode.log '0 40 79001 0\n40 80 79101 0\n'
check decode_tolerated_gap VALID decode.log '0 40 79001 0\n40.5 80 79101 0\n'
check decode_gap void decode.log '0 10 79001 0\n60 80 79101 0\n'
check decode_restarts_over_the_cap void decode.log '0 40 79001 0\n40.9 41 79101 0\n41.9 80 79201 0\n'
check decode_mostly_absent void decode.log "$(for i in $(seq 0 75); do printf '%s %s.01 %s 0\\n' $i $i $((79001 + i)); done)"
check decode_line_malformed void decode.log '0 40 79001\n40 80 79101 0\n'
check decode_out_of_order void decode.log '40 80 79101 0\n0 40 79001 0\n'
check render_reversed void rc.txt '0 75 5\n'
check reading_malformed void vcgencmd.log "1 temp=?'C frequency(0)=? throttled=0x0\n2 temp=50.0'C frequency(0)=2400000000 throttled=0x0\n"
check reading_bad_temp void vcgencmd.log "1 temp=.'C frequency(0)=1 throttled=0x0\n2 temp=50..0'C frequency(0)=1 throttled=0x0\n"
exit $((failures > 0))

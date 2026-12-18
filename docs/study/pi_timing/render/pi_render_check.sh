#!/bin/bash
# Judges an S4b run directory (pi_render_one.sh's runs/). Render and batch times are seconds of
# the monotonic /proc/uptime, two decimals (a 10 ms tick), judged in whole ticks; telemetry times
# are wall-clock seconds, used for nothing but order. Prints VALID and exits 0 only if:
# - rc.txt is the one line "rc start end", rc 0 and start < end, and the render's table has one
#   mismatch footer, its last line, reading zero;
# - decode.log is one "start end seed rc" line per batch, each start < end and no earlier than the
#   previous batch's end, every rc 0; the first batch started before the render, the last ended
#   after it;
# - inside the render no gap between one batch's end and the next one's start exceeds the
#   policy's longest and all of them together leave at most its share uncovered. A batch's span is
#   its process's lifetime, start-up included: the policy screens that a decoder was present beside
#   the render, restarts aside. It says nothing of continuous load, nor of a deadline: a 1 s gap is
#   longer than the whole answer allowance (0.573 s), which only a persistent decoder or jobs
#   marked against its idle intervals could judge;
# - at least two telemetry readings, each "time temp=T'C frequency(N)=HZ throttled=0x0" exactly.
# The policy is s4b-presence-v1 (gap <= 100 ticks, uncovered <= 1 %), written with the gaps to
# decode_gaps.txt. S4B_TEST_LIMITS="TICKS PERCENT" replaces it for the stand-in fixtures only, and
# the verdict is then TEST-VALID, never VALID. Usage: pi_render_check.sh RUNS_DIR
runs=$1
void() { echo "$1: void" >&2; exit 1; }
policy="s4b-presence-v1 gap<=100 ticks uncovered<=1 % tick=0.01 s"
max_gap=100 max_pct=1 verdict=VALID
if [ -n "${S4B_TEST_LIMITS:-}" ]; then
  read -r max_gap max_pct <<< "$S4B_TEST_LIMITS"
  [[ $max_gap =~ ^[0-9]+$ && $max_pct =~ ^[0-9]+$ ]] || void "S4B_TEST_LIMITS is not TICKS PERCENT"
  policy="test gap<=$max_gap ticks uncovered<=$max_pct % tick=0.01 s"
  verdict=TEST-VALID
fi
time_re='^[0-9]+([.][0-9]{1,2})?$'
awk 'END { exit NR != 1 }' "$runs/rc.txt" || void "rc.txt is not one record"
read -r rc render_start render_end extra < "$runs/rc.txt" || void "no rc.txt"
[[ $rc =~ ^-?[0-9]+$ && $render_start =~ $time_re && $render_end =~ $time_re && -z $extra ]] ||
  void "rc.txt is not rc start end"
[ "$rc" -eq 0 ] || void "render_bound returned $rc"
footer='^cold/hot pairs that played differently: '
[ "$(grep -c "$footer" "$runs"/out_75601.md)" -eq 1 ] &&
  [ "$(tail -n 1 "$runs"/out_75601.md)" = "cold/hot pairs that played differently: 0" ] ||
  void "the table did not end with its one footer reading zero mismatched pairs"
[ -s "$runs"/decode.log ] || void "no decode batch ran"
# Every time in integer ticks: seconds and up to two decimals, the decimals padded.
ticks='function ticks(t,  p) { split(t, p, "."); return p[1] * 100 + substr(p[2] "00", 1, 2) }'
awk -v re="$time_re" "$ticks"'
  NF != 4 || $1 !~ re || $2 !~ re || $3 !~ /^[0-9]+$/ || $4 !~ /^-?[0-9]+$/ ||
  !(ticks($1) < ticks($2)) || (NR > 1 && ticks($1) < prev) { bad = 1 }
  { prev = ticks($2) } END { exit bad }' "$runs"/decode.log ||
  void "a decode batch line is malformed, empty or out of order"
awk '$4 != 0 { bad = 1 } END { exit bad }' "$runs"/decode.log || void "a decode batch failed"
awk -v s="$render_start" -v e="$render_end" "$ticks"'
  NR == 1 { first = ticks($1) } { last = ticks($2) }
  END { exit !(s + 0 < e + 0 && ticks(s) < ticks(e) && first <= ticks(s) && last >= ticks(e)) }' \
  "$runs"/decode.log || void "the render interval is empty or reversed, or the decode did not overlap it"
awk -v s="$render_start" -v e="$render_end" -v max="$max_gap" -v pct="$max_pct" \
    -v policy="$policy" "$ticks"'
  BEGIN { s = ticks(s); e = ticks(e) }
  NR > 1 { from = prev > s ? prev : s; to = ticks($1) < e ? ticks($1) : e
           if (to > from) { gap = to - from; total += gap; if (gap > longest) longest = gap } }
  { prev = ticks($2) }
  END { printf "policy %s\ndecode gaps inside the render: longest %d ticks, total %d of %d\n",
               policy, longest, total, e - s
        exit !(longest <= max && 100 * total <= pct * (e - s)) }' "$runs"/decode.log \
  > "$runs"/decode_gaps.txt
gaps=$?
[ -s "$runs"/decode_gaps.txt ] || void "decode_gaps.txt was not written"
cat "$runs"/decode_gaps.txt
[ "$gaps" -eq 0 ] || void "a gap or the uncovered share beyond the policy"
[ "$(wc -l < "$runs"/vcgencmd.log)" -ge 2 ] || void "too few telemetry readings"
awk '$0 !~ /^[0-9]+ temp=[0-9]+([.][0-9]+)?\x27C frequency\([0-9]+\)=[0-9]+ throttled=0x0$/ {
       bad = 1 } END { exit bad }' "$runs"/vcgencmd.log ||
  void "a telemetry reading failed, is malformed or set a throttle flag"
echo "$verdict"

#!/bin/bash
# Judges an S4b run directory (pi_render_one.sh's runs/), every time in seconds of one monotonic
# clock (/proc/uptime). Prints VALID and exits 0 only if:
# - rc.txt is "rc start end" with rc 0 and start < end, and the render's table ends with zero
#   mismatched pairs;
# - decode.log is one "start end seed rc" line per batch, times numeric, each batch start < end and
#   starting no earlier than the previous one ended, every rc 0; the first batch started before the
#   render and the last ended after it;
# - inside the render no gap between one batch's end and the next one's start exceeds MAX_GAP_S
#   (1 s) and all of them together leave at most MAX_UNCOVERED (0.01) of it uncovered. A batch's
#   span is its process's lifetime, its start-up included, so this bounds the decoder's presence,
#   not its CPU load: the result says "a decoder ran beside the render, restarts aside", never
#   that the load was continuous. The longest gap and the uncovered time go to decode_gaps.txt
#   once the checks before them passed;
# - at least two telemetry readings, each "time temp=T'C frequency(N)=HZ throttled=0x0" exactly.
# Usage: pi_render_check.sh RUNS_DIR
runs=$1
void() { echo "$1: void" >&2; exit 1; }
num='^[0-9]+([.][0-9]+)?$'
read -r rc render_start render_end extra < "$runs/rc.txt" || void "no rc.txt"
[[ $rc =~ ^-?[0-9]+$ && $render_start =~ $num && $render_end =~ $num && -z $extra ]] ||
  void "rc.txt is not rc start end"
[ "$rc" -eq 0 ] || void "render_bound returned $rc"
awk -v s="$render_start" -v e="$render_end" 'BEGIN { exit !(s + 0 < e + 0) }' ||
  void "the render interval is empty or reversed"
grep -q "^cold/hot pairs that played differently: 0$" "$runs"/out_75601.md ||
  void "the table did not end with zero mismatched pairs"
[ -s "$runs"/decode.log ] || void "no decode batch ran"
awk -v num="$num" 'NF != 4 || $1 !~ num || $2 !~ num || $3 !~ /^[0-9]+$/ || $4 !~ /^-?[0-9]+$/ ||
                   !($1 + 0 < $2 + 0) || (NR > 1 && $1 + 0 < prev) { bad = 1 }
                   { prev = $2 + 0 } END { exit bad }' "$runs"/decode.log ||
  void "a decode batch line is malformed, empty or out of order"
awk '$4 != 0 { bad = 1 } END { exit bad }' "$runs"/decode.log || void "a decode batch failed"
awk -v s="$render_start" -v e="$render_end" 'NR == 1 { first = $1 + 0 } { last = $2 + 0 }
  END { exit !(first <= s + 0 && last >= e + 0) }' "$runs"/decode.log ||
  void "the decode did not overlap the whole render"
awk -v s="$render_start" -v e="$render_end" -v max="${MAX_GAP_S:-1}" \
    -v frac="${MAX_UNCOVERED:-0.01}" '
  NR > 1 { from = prev > s + 0 ? prev : s + 0; to = $1 + 0 < e + 0 ? $1 + 0 : e + 0
           if (to > from) { gap = to - from; total += gap; if (gap > longest) longest = gap } }
  { prev = $2 + 0 }
  END { printf "decode gaps inside the render: longest %.3f s, total %.3f s of %.3f s\n",
               longest, total, e - s
        exit !(longest <= max + 0 && total <= frac * (e - s)) }' "$runs"/decode.log \
  > "$runs"/decode_gaps.txt
gaps=$?
[ -s "$runs"/decode_gaps.txt ] || void "decode_gaps.txt was not written"
cat "$runs"/decode_gaps.txt
[ "$gaps" -eq 0 ] ||
  void "a gap over ${MAX_GAP_S:-1} s, or more than ${MAX_UNCOVERED:-0.01} of the render uncovered"
[ "$(wc -l < "$runs"/vcgencmd.log)" -ge 2 ] || void "too few telemetry readings"
awk '$0 !~ /^[0-9]+ temp=[0-9]+([.][0-9]+)?\x27C frequency\([0-9]+\)=[0-9]+ throttled=0x0$/ {
       bad = 1 } END { exit bad }' "$runs"/vcgencmd.log ||
  void "a telemetry reading failed, is malformed or set a throttle flag"
echo "VALID"

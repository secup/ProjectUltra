#!/bin/bash
# Judges an S4b run directory (pi_render_one.sh's runs/): prints VALID and exits 0 only if the
# render returned 0 and its table ends with zero mismatched pairs; every decode batch returned 0,
# the first started before the render and the last ended after it, and no gap between one batch's
# end and the next one's start inside the render exceeded MAX_GAP_S (1 s: a process restart), so
# the decode loaded the whole render (the longest gap and the uncovered time go to
# decode_gaps.txt either way); and at least two telemetry readings, every one complete and
# unthrottled. Usage: pi_render_check.sh RUNS_DIR
runs=$1
read -r rc render_start render_end < "$runs/rc.txt" || { echo "no rc.txt: void" >&2; exit 1; }
void() { echo "$1: void" >&2; exit 1; }
[ "$rc" -eq 0 ] || void "render_bound returned $rc"
grep -q "^cold/hot pairs that played differently: 0$" "$runs"/out_75601.md ||
  void "the table did not end with zero mismatched pairs"
[ -s "$runs"/decode.log ] || void "no decode batch ran"
awk '$4 != 0 { bad = 1 } END { exit bad }' "$runs"/decode.log || void "a decode batch failed"
awk -v s="$render_start" -v e="$render_end" 'NR == 1 { first = $1 } { last = $2 }
  END { exit !(first <= s && last >= e) }' "$runs"/decode.log ||
  void "the decode did not overlap the whole render"
# Every restart inside the render: the longest gap, and the uncovered time, recorded either way.
awk -v s="$render_start" -v e="$render_end" -v max="${MAX_GAP_S:-1}" '
  NR > 1 { from = prev > s ? prev : s; to = $1 < e ? $1 : e
           if (to > from) { gap = to - from; total += gap; if (gap > longest) longest = gap } }
  { prev = $2 }
  END { printf "decode gaps inside the render: longest %.3f s, total %.3f s\n", longest, total
        exit longest > max }' "$runs"/decode.log | tee "$runs"/decode_gaps.txt
[ "${PIPESTATUS[0]}" -eq 0 ] || void "a gap between decode batches exceeded ${MAX_GAP_S:-1} s"
[ "$(wc -l < "$runs"/vcgencmd.log)" -ge 2 ] || void "too few telemetry readings"
awk 'NF != 4 || $NF != "throttled=0x0" { bad = 1 } END { exit bad }' "$runs"/vcgencmd.log ||
  void "a telemetry reading failed or set a throttle flag"
echo "VALID"

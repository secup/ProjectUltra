#!/bin/bash
# The S4b re-time (#276): ONE render_bound (seeds 75601-75800, the loaded run's, so the two are
# paired by seed) beside ONE receiver's decode, the station's real contention: a station renders
# its answer while its receiver still reads. The decode is ofdm_fer's worst read (wideband rung 13,
# ITU Poor at 12 dB, every first read refused, the decode-cost rows' load), restarted on new seeds
# until the render ends. vcgencmd every 10 s and once after the run.
# VALID only if: the render returned 0 and its table ends with zero mismatched pairs; every decode
# batch returned 0, the first started before the render and the last ended after it (batches run
# back to back, so the decode overlapped the whole render); every telemetry reading succeeded,
# the final one included, and none set a throttle flag. A second run needs runs/ moved away first.
# R, T and VCGENCMD are overridable for test_pi_render_one.sh.
R=${R:-~/v2-render-s4b}
cd "$R" || exit 1
T=${T:-tree/build-rel/tools}
VCGENCMD=${VCGENCMD:-vcgencmd}
[ -e runs ] && { echo "runs/ exists: move it away first" >&2; exit 1; }
mkdir runs
reading() {  # one telemetry line, or a FAILED line if any query fails
  local temp clock throttled
  temp=$("$VCGENCMD" measure_temp) && clock=$("$VCGENCMD" measure_clock arm) &&
    throttled=$("$VCGENCMD" get_throttled) &&
    echo "$(date +%s) $temp $clock $throttled" >> runs/vcgencmd.log ||
    echo "$(date +%s) FAILED" >> runs/vcgencmd.log
}
( while [ ! -e runs/done ]; do reading; sleep 10; done ) &
telemetry=$!
( s=79001
  while [ ! -e runs/done ]; do
    start=$(date +%s.%N)
    "$T/ofdm_fer" --rung 13 --snr-db 12 --fading poor --frames 100 --estimate resoft --jobs 1 \
      --seed "$s" > /dev/null 2>> runs/decode_err.txt
    rc=$?
    echo "$start $(date +%s.%N) $s $rc" >> runs/decode.log  # start end seed rc
    [ "$rc" -eq 0 ] || break
    s=$((s + 100))
  done ) &
decode=$!
sleep 5  # the decode is reading before the render starts
render_start=$(date +%s.%N)
"$T/render_bound" --first-seed 75601 --seeds 200 > runs/out_75601.md 2> runs/err_75601.txt
rc=$?
render_end=$(date +%s.%N)
echo "render rc $rc $render_start $render_end" > runs/rc.txt
date +%s > runs/done
wait "$decode"  # the batch in flight ends
wait "$telemetry"
reading  # the reading after the run
void() { echo "$1: void" >&2; exit 1; }
[ "$rc" -eq 0 ] || void "render_bound returned $rc"
grep -q "^cold/hot pairs that played differently: 0$" runs/out_75601.md ||
  void "the table did not end with zero mismatched pairs"
[ -s runs/decode.log ] || void "no decode batch ran"
awk '$4 != 0 { bad = 1 } END { exit bad }' runs/decode.log || void "a decode batch failed"
awk -v s="$render_start" -v e="$render_end" 'NR == 1 { first = $1 } { last = $2 }
  END { exit !(first <= s && last >= e) }' runs/decode.log ||
  void "the decode did not overlap the whole render"
[ "$(wc -l < runs/vcgencmd.log)" -ge 2 ] || void "too few telemetry readings"
awk 'NF != 4 || $NF != "throttled=0x0" { bad = 1 } END { exit bad }' runs/vcgencmd.log ||
  void "a telemetry reading failed or set a throttle flag"
echo "VALID"

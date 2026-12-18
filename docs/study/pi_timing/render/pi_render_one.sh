#!/bin/bash
# The S4b re-time (#276): ONE render_bound (seeds 75601-75800, the loaded run's, so the two are
# paired by seed) beside ONE receiver's decode, the station's real contention: a station renders
# its answer while its receiver still reads. The decode is ofdm_fer's worst read (wideband rung 13,
# ITU Poor at 12 dB, every first read refused, the decode-cost rows' load), restarted on new seeds
# until the render ends. vcgencmd every 10 s and once after the run.
# VALID only if: the render returned 0 and its table ends with zero mismatched pairs; every decode
# batch returned 0, the first started before the render and the last ended after it, and no gap
# between one batch's end and the next one's start exceeded MAX_GAP_S (1 s: a process restart),
# so the decode loaded the whole render; every telemetry reading succeeded,
# the final one included, and none set a throttle flag. A second run needs runs/ moved away first.
# pi_render_check.sh judges the run. R, T and VCGENCMD are overridable for test_pi_render_one.sh.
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
echo "$rc $render_start $render_end" > runs/rc.txt  # rc, render start, render end
date +%s > runs/done
wait "$decode"  # the batch in flight ends
wait "$telemetry"
reading  # the reading after the run
bash "$(dirname "$0")/pi_render_check.sh" runs

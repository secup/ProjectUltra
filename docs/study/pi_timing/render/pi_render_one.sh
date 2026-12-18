#!/bin/bash
# The S4b re-time (#276): ONE render_bound (seeds 75601-75800, the loaded run's, so the two are
# paired by seed) beside ONE receiver's decode, the station's real contention: a station renders
# its answer while its receiver still reads. The decode is ofdm_fer's worst read (wideband rung 13,
# ITU Poor at 12 dB, every first read refused, the decode-cost rows' load), restarted on new seeds
# until the render ends. vcgencmd every 10 s and once after the run. pi_render_check.sh judges
# the run under its registered policy (its header lists what VALID requires: a decoder present
# beside the whole render, restarts aside; no claim of continuous load or of a deadline). Render
# and batch times are the monotonic /proc/uptime, telemetry times wall clock. A second run
# needs runs/ moved away first. R, T and VCGENCMD are overridable for test_pi_render_one.sh.
here=$(cd "$(dirname "$0")" && pwd) || exit 1
R=${R:-~/v2-render-s4b}
cd "$R" || exit 1
T=${T:-tree/build-rel/tools}
VCGENCMD=${VCGENCMD:-vcgencmd}
[ -e runs ] && { echo "runs/ exists: move it away first" >&2; exit 1; }
mkdir runs || exit 1
uptime_s() { local up rest; read -r up rest < /proc/uptime && echo "$up"; }
# One telemetry line, or a FAILED line if any query fails; fails itself only if neither line
# could be written, which voids the run (the log would hold only the readings that came before).
reading() {
  local temp clock throttled
  temp=$("$VCGENCMD" measure_temp) && clock=$("$VCGENCMD" measure_clock arm) &&
    throttled=$("$VCGENCMD" get_throttled) &&
    echo "$(date +%s) $temp $clock $throttled" >> runs/vcgencmd.log ||
    echo "$(date +%s) FAILED" >> runs/vcgencmd.log
}
( while [ ! -e runs/done ]; do reading || exit 1; sleep 10; done ) &
telemetry=$!
( s=79001
  while [ ! -e runs/done ]; do
    start=$(uptime_s)
    "$T/ofdm_fer" --rung 13 --snr-db 12 --fading poor --frames 100 --estimate resoft --jobs 1 \
      --seed "$s" > /dev/null 2>> runs/decode_err.txt
    rc=$?
    echo "$start $(uptime_s) $s $rc" >> runs/decode.log  # start end seed rc
    [ "$rc" -eq 0 ] || break
    s=$((s + 100))
  done ) &
decode=$!
sleep 5  # the decode is reading before the render starts
render_start=$(uptime_s)
"$T/render_bound" --first-seed 75601 --seeds 200 > runs/out_75601.md 2> runs/err_75601.txt
rc=$?
render_end=$(uptime_s)
echo "$rc $render_start $render_end" > runs/rc.txt  # rc, render start, render end
date +%s > runs/done
wait "$decode"  # the batch in flight ends
wait "$telemetry" || { echo "a telemetry reading was not written: void" >&2; exit 1; }
reading || { echo "the reading after the run was not written: void" >&2; exit 1; }
bash "$here/pi_render_check.sh" runs

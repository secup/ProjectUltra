#!/bin/bash
# Pi 5 render timing, registered on #276: four concurrent single-thread render_bound instances
# (seeds 75601-75800, 50 each), vcgencmd temperature and throttle logged every 10 s and once more
# after the workers end. Exits non-zero, and prints no VALID, unless every worker returned 0, every
# reading succeeded and is well formed (two at least), and none shows a throttle flag (Codex on
# #351); merge.py then checks each output's seeds, cases and footer before any verdict.
# RENDER_ROOT and RENDER_INTERVAL (seconds) exist for test_pi_render_run.py's stand-ins.
cd "${RENDER_ROOT:-$HOME/v2-render-c2314649}" || exit 1
B=tree/build-rel/tools/render_bound
if [ -e runs ]; then echo "runs/ exists: a fresh directory per run"; exit 1; fi
mkdir runs
# One reading: a line only if both queries succeeded, else a failure marker.
reading() {
  local temp throttled
  temp=$(vcgencmd measure_temp) && throttled=$(vcgencmd get_throttled) &&
    echo "$(date +%s) $temp $throttled" >> runs/vcgencmd.log || touch runs/vcgencmd_failed
}
( while [ ! -e runs/done ]; do
    reading
    sleep "${RENDER_INTERVAL:-10}"
  done ) &
logger=$!
pids=""
for s in 75601 75651 75701 75751; do
  "$B" --first-seed "$s" --seeds 50 > "runs/out_$s.md" 2> "runs/err_$s.txt" &
  pids="$pids $!"
done
status=0
for p in $pids; do
  wait "$p"
  rc=$?
  echo "pid $p rc $rc" >> runs/rc.txt
  [ "$rc" -eq 0 ] || status=1
done
date +%s > runs/done
wait "$logger"
reading  # a flag set in the last interval
lines=$(grep -c . runs/vcgencmd.log 2>/dev/null)
if [ -e runs/vcgencmd_failed ]; then echo "a vcgencmd reading failed"; status=1; fi
if [ "${lines:-0}" -lt 2 ]; then echo "fewer than two readings"; status=1; fi
if grep -v -q -E "^[0-9]+ temp=[0-9.]+'C throttled=0x[0-9a-fA-F]+$" runs/vcgencmd.log; then
  echo "a malformed reading"; status=1
fi
if grep -v -q "throttled=0x0$" runs/vcgencmd.log; then echo "a throttle flag was set"; status=1; fi
[ "$status" -eq 0 ] && echo VALID
exit "$status"

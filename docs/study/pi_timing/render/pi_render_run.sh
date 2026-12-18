#!/bin/bash
# Pi 5 render timing, registered on #276: four concurrent single-thread render_bound instances
# (seeds 75601-75800, 50 each), vcgencmd temperature and throttle logged every 10 s. Exits
# non-zero, and prints no VALID, unless every worker returned 0 and no throttle flag was ever set
# (Codex on #351); merge.py then checks each output's seeds and footer before any verdict.
cd ~/v2-render-c2314649 || exit 1
B=tree/build-rel/tools/render_bound
if [ -e runs ]; then echo "runs/ exists: a fresh directory per run"; exit 1; fi
mkdir runs
( while [ ! -e runs/done ]; do
    echo "$(date +%s) $(vcgencmd measure_temp) $(vcgencmd get_throttled)" >> runs/vcgencmd.log
    sleep 10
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
if grep -v -q "throttled=0x0" runs/vcgencmd.log; then echo "a throttle flag was set"; status=1; fi
[ "$status" -eq 0 ] && echo VALID
exit "$status"

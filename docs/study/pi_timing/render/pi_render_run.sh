#!/bin/bash
# Pi 5 render timing, registered on #276: four concurrent single-thread render_bound instances
# (seeds 75601-75800, 50 each), vcgencmd temperature and throttle logged every 10 s.
cd ~/v2-render-c2314649 || exit 1
B=tree/build-rel/tools/render_bound
mkdir -p runs
( while [ ! -e runs/done ]; do
    echo "$(date +%s) $(vcgencmd measure_temp) $(vcgencmd get_throttled)" >> runs/vcgencmd.log
    sleep 10
  done ) &
pids=""
for s in 75601 75651 75701 75751; do
  "$B" --first-seed "$s" --seeds 50 > "runs/out_$s.md" 2> "runs/err_$s.txt" &
  pids="$pids $!"
done
for p in $pids; do wait "$p"; echo "pid $p rc $?" >> runs/rc.txt; done
date +%s > runs/done

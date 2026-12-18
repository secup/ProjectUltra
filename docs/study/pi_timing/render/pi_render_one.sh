#!/bin/bash
# The S4b re-time (#276): ONE render_bound (seeds 75601-75800, the loaded run's, so the two are
# paired by seed) beside ONE receiver's decode, the station's real contention: a station renders
# its answer while its receiver still reads. The decode is ofdm_fer's worst read (wideband rung 13,
# ITU Poor at 12 dB, every first read refused, the decode-cost rows' load), restarted on new seeds
# until the render ends. vcgencmd every 10 s; a run with any throttle flag set is void.
# Exits non-zero unless the render returned 0 (every cold/hot pair played alike) and its table
# ended; a second run needs runs/ moved away first, so no stale marker or output is read.
cd ~/v2-render-s4b || exit 1
T=tree/build-rel/tools
[ -e runs ] && { echo "runs/ exists: move it away first" >&2; exit 1; }
mkdir runs
( while [ ! -e runs/done ]; do
    echo "$(date +%s) $(vcgencmd measure_temp) $(vcgencmd measure_clock arm)" \
         "$(vcgencmd get_throttled)" >> runs/vcgencmd.log
    sleep 10
  done ) &
( s=79001
  while [ ! -e runs/done ]; do
    "$T/ofdm_fer" --rung 13 --snr-db 12 --fading poor --frames 100 --estimate resoft --jobs 1 \
      --seed "$s" > /dev/null 2>> runs/decode_err.txt
    echo "$(date +%s) decode seed $s rc $?" >> runs/decode.log
    s=$((s + 100))
  done ) &
sleep 5  # the decode is reading before the render starts
"$T/render_bound" --first-seed 75601 --seeds 200 > runs/out_75601.md 2> runs/err_75601.txt
rc=$?
echo "render rc $rc" > runs/rc.txt
date +%s > runs/done
wait
[ "$rc" -eq 0 ] || { echo "render_bound returned $rc: void" >&2; exit 1; }
grep -q "^cold/hot pairs that played differently: 0$" runs/out_75601.md ||
  { echo "the table did not end with zero mismatched pairs: void" >&2; exit 1; }
if awk '{ print $NF }' runs/vcgencmd.log | grep -qv "^throttled=0x0$"; then
  echo "a throttle flag was set: void" >&2; exit 1
fi
echo "VALID"

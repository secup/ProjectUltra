#!/bin/bash
# The S4b re-time (#276): ONE render_bound (seeds 75601-75800, the loaded run's, so the two are
# paired by seed) beside ONE receiver's decode, the station's real contention: a station renders
# its answer while its receiver still reads. The decode is ofdm_fer's worst read (wideband rung 13,
# ITU Poor at 12 dB, every first read refused, the decode-cost rows' load), restarted on new seeds
# until the render ends. vcgencmd every 10 s; a run with any throttle flag set is void.
cd ~/v2-render-s4b || exit 1
T=tree/build-rel/tools
mkdir -p runs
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
echo "render rc $?" > runs/rc.txt
date +%s > runs/done
wait

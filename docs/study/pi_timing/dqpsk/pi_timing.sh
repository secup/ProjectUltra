#!/bin/bash
# Pi 5 decode-cost timing for DQPSK (rung 3):
# robust_fer push times, Release, --jobs 1 per process. Cold: one process on an idle Pi. Loaded:
# four identical processes at once. Builds: onepass (no rereads), shipped, timers (shipped + a
# stderr line per extra pass). The method of rx.md's Decode costs and the spread runs.
set -u
R=~/v2-timing-spread/dpsk
OUT=$R/runs
mkdir -p $OUT
declare -A BIN=([shipped]=$R/tree/build-rel/tools/robust_fer
                [onepass]=$R/variants/onepass/build-rel/tools/robust_fer
                [timers]=$R/variants/timers/build-rel/tools/robust_fer)
INV=("dqpsk_awgn|--rung 3 --fading awgn --snr-db -5,-4.5"
     "dqpsk_awgnppm|--rung 3 --fading awgn --snr-db -4.5 --clock-ppm 250"
     "dqpsk_good|--rung 3 --fading good --snr-db -2,0")
COMMON="--frames 40 --seed 57001 --jobs 1"
state() {
  echo "$1 $(date +%T) $(vcgencmd measure_temp) $(vcgencmd measure_clock arm) $(vcgencmd get_throttled) load=$(cut -d' ' -f1 /proc/loadavg)"
}
sampler() {
  while [ ! -e $OUT/stop_$1 ]; do state "  during $1" >> $OUT/vcgencmd_during.log; sleep 5; done
}
for mode in cold loaded; do
  for build in onepass shipped timers; do
    for inv in "${INV[@]}"; do
      name=${inv%%|*}; args=${inv#*|}; tag=${mode}_${build}_${name}
      sleep 20
      state "before $tag" >> $OUT/vcgencmd.log
      sampler $tag & spid=$!
      if [ $mode = cold ]; then
        ${BIN[$build]} $args $COMMON > $OUT/$tag.p1.md 2>&1
      else
        pids=()
        for p in 1 2 3 4; do ${BIN[$build]} $args $COMMON > $OUT/$tag.p$p.md 2>&1 & pids+=($!); done
        for pid in "${pids[@]}"; do wait $pid; done
      fi
      touch $OUT/stop_$tag; wait $spid
      state "after $tag" >> $OUT/vcgencmd.log
      echo "done $tag" >> $OUT/progress.log
    done
  done
done
echo done > $OUT/TIMING_ALL_DONE

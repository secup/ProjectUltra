#!/bin/zsh
B=/private/tmp/claude-501/s/488266936879/scratchpad/bottom_study/final_ref/bottom_study_ref
cd /private/tmp/claude-501/s/488266936879/scratchpad/bottom_study/final_ref
run() { local name=$1 ch=$2 sy=$3 snrs=$4; shift 4
  $B "$@" --channel $ch --sync $sy --snr $snrs --frames 200 --seed0 52201 --jobs 5 > ${name}_${ch}_${sy}.txt 2>&1; }
AW_U=-17,-16.5,-16,-15.5,-15
AW_S=-16,-15.5,-15,-14.5,-14,-13.5
AW_7=-16.5,-16,-15.5,-15,-14.5
GD=-14,-13,-12,-11,-10,-9,-8,-7,-6
MP=-15,-14,-13,-12,-11,-10,-9,-8,-7
# 47 bps, as written
for cr in 0 1500 750; do
  case $cr in 0) A=$AW_U;; 1500) A=$AW_S;; 750) A=$AW_7;; esac
  run ref$cr awgn genie $A --wave ref --chip-rate $cr
  run ref$cr good genie $GD --wave ref --chip-rate $cr
  run ref$cr awgn real $A --wave ref --chip-rate $cr
  run ref$cr good real $GD --wave ref --chip-rate $cr
done
for cr in 0 1500; do
  for ch in moderate poor; do
    run ref$cr $ch genie $MP --wave ref --chip-rate $cr
    run ref${cr}csi $ch genie $MP --wave ref --chip-rate $cr --est genie
    run ref${cr}known $ch genie $MP --wave ref --chip-rate $cr --est known
  done
  run ref${cr}csi good genie $GD --wave ref --chip-rate $cr --est genie
  run ref${cr}known good genie $GD --wave ref --chip-rate $cr --est known
done
run ref0csi awgn genie $AW_U --wave ref --chip-rate 0 --est genie
run ref1500csi awgn genie $AW_U --wave ref --chip-rate 1500 --est genie
for ch in moderate poor; do run ref0 $ch real $MP --wave ref --chip-rate 0; done
run ref750 moderate genie $MP --wave ref --chip-rate 750
run ref750 poor genie $MP --wave ref --chip-rate 750
# 94 bps
run r2_ref0 awgn genie -14.5,-14,-13.5,-13,-12.5,-12 --wave ref --chip-rate 0 --rate-den 2
run r2_ref0 awgn real -14.5,-14,-13.5,-13,-12.5,-12 --wave ref --chip-rate 0 --rate-den 2
run r2_ref0 good genie -12,-11,-10,-9,-8,-7,-6,-5,-4 --wave ref --chip-rate 0 --rate-den 2
run r2_ref1500 awgn genie -13.5,-13,-12.5,-12,-11.5,-11 --wave ref --chip-rate 1500 --rate-den 2
run r2_ref1500 good genie -12,-11,-10,-9,-8,-7,-6,-5,-4 --wave ref --chip-rate 1500 --rate-den 2
run r2_ref0 poor genie -13,-12,-11,-10,-9,-8,-7,-6 --wave ref --chip-rate 0 --rate-den 2
echo REF BATCH DONE

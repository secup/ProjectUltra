#!/bin/zsh
# one.sh NAME CHANNEL SYNC SNRS ARGS... : one 200-frame curve, skipped when its file is complete
B=${BIN:-/private/tmp/claude-501/s/488266936879/scratchpad/bottom_study/final_ref/bottom_study_ref}
cd ${OUTDIR:-/private/tmp/claude-501/s/488266936879/scratchpad/bottom_study/final_ref}
name=$1 ch=$2 sy=$3 snrs=$4; shift 4
out=${name}_${ch}_${sy}.txt
nice -n 10 $B "$@" --channel $ch --sync $sy --snr $snrs --frames 200 --seed0 52201 --jobs 4 > $out.part 2>&1 && mv $out.part $out

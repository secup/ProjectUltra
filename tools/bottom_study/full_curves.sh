#!/usr/bin/env bash
# The bottom-rung study's full FER curves: 200 frames a point, seeds 52201-52400 (frame f on seed
# 52201 + f), one file per arm x channel x sync. Usage:
#   tools/bottom_study/full_curves.sh BIN_DIR OUT_DIR [JOBS] [GROUP]
# BIN_DIR holds bottom_study and code_floor (cmake target names, tools/ in the build tree);
# GROUP is "pending" (the curves the Mac did not finish, default), "measured" (the ones it did,
# for a cross-check) or "all". Each output row: snr frames fails fer lo95 hi95 chirp_miss
# timing_rms cfo_rms passes iters rx_ms papr. A finished file is skipped on a rerun.
set -u
BIN=${1:?bin dir}
OUT=${2:?out dir}
JOBS=${3:-8}
GROUP=${4:-pending}
mkdir -p "$OUT"

run() {  # run GROUP NAME CHANNEL SYNC SNRS ARGS...
    local group=$1 name=$2 ch=$3 sy=$4 snrs=$5
    shift 5
    [[ $GROUP == all || $GROUP == "$group" ]] || return 0
    local out="$OUT/${name}_${ch}_${sy}.txt"
    [[ -s $out ]] && return 0
    "$BIN/bottom_study" "$@" --channel "$ch" --sync "$sy" --snr "$snrs" --frames 200 \
        --seed0 52201 --jobs "$JOBS" > "$out.part" 2>&1 && mv "$out.part" "$out"
}

FSK16="--wave fsk16"
FSK16ID="--wave fsk16 --passes 4"
FSK64="--wave mfsk --m 64 --pilot 0"
CHIRP64="--wave css --m 64 --pilot 16"
CHIRP64ID="--wave css --m 64 --pilot 16 --passes 4"
CHIRP128="--wave css --m 128 --pilot 20"
CHIRP256="--wave css --m 256 --pilot 16"
DSSS="--wave dsss --sf 8 --pilot 8 --passes 3"
REF0="--wave ref --chip-rate 0"          # the coordinator's arm, unspread
REF750="--wave ref --chip-rate 750"
REF1500="--wave ref --chip-rate 1500"
R2="--rate-den 2"                        # 16-FSK and reference-phase at 93.75 bps
F512="--frame-s 5.12"                    # chirp / DSSS at 93.75 bps

AW_16=-13.5,-13,-12.5,-12,-11.5
GOOD=-14,-13,-12,-11,-10,-9,-8,-7,-6,-5
MODP=-15,-14,-13,-12,-11,-10,-9,-8

# ---- pending: not run to 200 frames on the Mac ----
# Reference-phase arm (as specified), tracking-loss bounds (--est genie: perfect CSI for its
# correlator; --est known: the whole symbol known, the data-aided bound), every channel.
for arm in REF0 REF750 REF1500; do
    a=${!arm}; n=$(echo "$arm" | tr 'A-Z' 'a-z')
    run pending "$n" awgn genie -17,-16.5,-16,-15.5,-15,-14.5,-14,-13.5 $a
    run pending "$n" awgn real -17,-16.5,-16,-15.5,-15,-14.5,-14,-13.5 $a
    run pending "$n" good genie $GOOD $a
    run pending "$n" good real $GOOD $a
    for ch in moderate poor; do
        run pending "$n" $ch genie $MODP $a
        run pending "$n" $ch real $MODP $a
    done
    for ch in awgn good moderate poor; do
        [[ $ch == awgn ]] && g=-17,-16.5,-16,-15.5,-15,-14.5,-14 || g=$MODP
        [[ $ch == good ]] && g=$GOOD
        run pending "${n}csi" $ch genie $g $a --est genie
        run pending "${n}known" $ch genie $g $a --est known
    done
done
# 93.75 bps: reference-phase R1/2 and the DSSS / 16-FSK rows the Mac did not finish.
for arm in REF0 REF1500; do
    a=${!arm}; n=r2_$(echo "$arm" | tr 'A-Z' 'a-z')
    run pending "$n" awgn genie -14.5,-14,-13.5,-13,-12.5,-12,-11.5,-11 $a $R2
    run pending "$n" awgn real -14.5,-14,-13.5,-13,-12.5,-12,-11.5,-11 $a $R2
    run pending "$n" good genie -12,-11,-10,-9,-8,-7,-6,-5,-4,-3 $a $R2
    run pending "$n" good real -12,-11,-10,-9,-8,-7,-6,-5,-4,-3 $a $R2
    run pending "$n" moderate genie -13,-12,-11,-10,-9,-8,-7,-6 $a $R2
    run pending "$n" poor genie -13,-12,-11,-10,-9,-8,-7,-6 $a $R2
done
run pending r2_dsss good real -13,-12,-11,-10,-9,-8,-7,-6,-5 $DSSS $F512
run pending r2_dssstail good genie -6,-5 $DSSS $F512
for ch in moderate poor; do
    run pending r2_fsk16 $ch genie -10,-9,-8,-7,-6,-5 $FSK16 $R2
    run pending r2_fsk16 $ch real -10,-9,-8,-7,-6,-5 $FSK16 $R2
    run pending r2_dsss $ch genie -13,-12,-11,-10,-9,-8 $DSSS $F512
    run pending r2_dsss $ch real -13,-12,-11,-10,-9,-8 $DSSS $F512
    run pending fsk16id $ch genie -12,-11,-10,-9,-8 $FSK16ID
    run pending fsk16id $ch real -12,-11,-10,-9,-8 $FSK16ID
    run pending fsk64 $ch real -12,-11,-10,-9,-8 $FSK64
    run pending chirp128 $ch real -12,-11,-10,-9,-8 $CHIRP128
done
run pending r2_fsk16id awgn real -12,-11.5,-11,-10.5,-10 $FSK16ID $R2
run pending r2_fsk16id good real -10,-9,-8,-7,-6,-5,-4 $FSK16ID $R2
# Sound-card clock offset (the receiving card fast by P ppm), real sync, AWGN.
for ppm in 100 -150; do
    run pending "fsk16_ppm$ppm" awgn real -13,-12.5,-12,-11.5 $FSK16 --clock-ppm $ppm
    run pending "dsss_nodrift_ppm$ppm" awgn real -16,-15,-14,-13,-12 $DSSS --clock-ppm $ppm
    run pending "dsss_drift_ppm$ppm" awgn real -16.5,-16,-15.5,-15,-14.5 $DSSS --drift --clock-ppm $ppm
    run pending "ref0_ppm$ppm" awgn real -16.5,-16,-15.5,-15,-14.5 $REF0 --clock-ppm $ppm
    run pending "ref1500_ppm$ppm" awgn real -15,-14,-13,-12,-11,-10 $REF1500 --clock-ppm $ppm
done
run pending dsss_drift_ppm0 awgn real -16.5,-16,-15.5,-15,-14.5 $DSSS --drift

# ---- measured: run to 200 frames on the Mac (cross-check) ----
run measured fsk16 awgn genie $AW_16 $FSK16
run measured fsk16 awgn real $AW_16 $FSK16
run measured fsk16 good genie -11,-10,-9,-8,-7,-6,-5 $FSK16
run measured fsk16 good real -11,-10,-9,-8,-7,-6,-5 $FSK16
run measured fsk16id awgn genie -14,-13.5,-13,-12.5,-12 $FSK16ID
run measured fsk16id awgn real -14,-13.5,-13,-12.5,-12 $FSK16ID
run measured fsk16id good genie -12,-11,-10,-9,-8,-7,-6 $FSK16ID
run measured fsk16id good real -12,-11,-10,-9,-8,-7,-6 $FSK16ID
run measured fsk64 awgn genie -14,-13.5,-13,-12.5,-12 $FSK64
run measured fsk64 awgn real -14,-13.5,-13,-12.5,-12 $FSK64
run measured fsk64 good genie -12,-11,-10,-9,-8,-7,-6 $FSK64
run measured fsk64 good real -12,-11,-10,-9,-8,-7,-6 $FSK64
run measured chirp64 awgn genie $AW_16 $CHIRP64
run measured chirp64 awgn real $AW_16 $CHIRP64
run measured chirp64 good genie -11,-10,-9,-8,-7,-6,-5 $CHIRP64
run measured chirp64 good real -11,-10,-9,-8,-7,-6,-5 $CHIRP64
run measured chirp64id awgn genie -14,-13.5,-13,-12.5,-12 $CHIRP64ID
run measured chirp64id awgn real -14,-13.5,-13,-12.5,-12 $CHIRP64ID
run measured chirp64id good genie -12,-11,-10,-9,-8,-7,-6 $CHIRP64ID
run measured chirp64id good real -12,-11,-10,-9,-8,-7,-6 $CHIRP64ID
run measured chirp128 awgn genie -15,-14.5,-14,-13.5,-13 $CHIRP128
run measured chirp128 awgn real -15,-14.5,-14,-13.5,-13 $CHIRP128
run measured chirp128 good genie -12,-11,-10,-9,-8,-7,-6 $CHIRP128
run measured chirp128 good real -12,-11,-10,-9,-8,-7,-6 $CHIRP128
run measured chirp256 awgn genie -15.5,-15,-14.5,-14,-13.5 $CHIRP256
run measured chirp256 awgn real -15.5,-15,-14.5,-14,-13.5 $CHIRP256
run measured chirp256 good genie -11,-10,-9,-8,-7,-6,-5 $CHIRP256
run measured chirp256 good real -11,-10,-9,-8,-7,-6,-5 $CHIRP256
run measured dsss awgn genie -17,-16.5,-16,-15.5,-15 $DSSS
run measured dsss awgn real -17,-16.5,-16,-15.5,-15 $DSSS
run measured dsss good genie -14,-13,-12,-11,-10,-9,-8 $DSSS
run measured dsss good real -14,-13,-12,-11,-10,-9,-8 $DSSS
for w in FSK16 DSSS CHIRP128 FSK64; do
    a=${!w}; n=$(echo "$w" | tr 'A-Z' 'a-z')
    [[ $w == DSSS ]] && g=-15,-14,-13,-12,-11 || g=-12,-11,-10,-9,-8
    run measured "$n" moderate genie $g $a
    run measured "$n" poor genie $g $a
done
run measured fsk16 moderate real -12,-11,-10,-9,-8 $FSK16
run measured fsk16 poor real -12,-11,-10,-9,-8 $FSK16
run measured dsss moderate real -15,-14,-13,-12,-11 $DSSS
run measured dsss poor real -15,-14,-13,-12,-11 $DSSS
run measured r2_fsk16 awgn genie -11.5,-11,-10.5,-10,-9.5 $FSK16 $R2
run measured r2_fsk16 awgn real -11.5,-11,-10.5,-10,-9.5 $FSK16 $R2
run measured r2_fsk16 good genie -10,-9,-8,-7,-6,-5,-4,-3 $FSK16 $R2
run measured r2_fsk16 good real -10,-9,-8,-7,-6,-5,-4,-3 $FSK16 $R2
run measured r2_fsk16id awgn genie -12,-11.5,-11,-10.5,-10 $FSK16ID $R2
run measured r2_fsk16id good genie -10,-9,-8,-7,-6,-5,-4 $FSK16ID $R2
run measured r2_chirp64 awgn genie -12.5,-12,-11.5,-11,-10.5 --wave css --m 64 --pilot 20 $F512
run measured r2_chirp64 awgn real -12.5,-12,-11.5,-11,-10.5 --wave css --m 64 --pilot 20 $F512
run measured r2_chirp64 good genie -10,-9,-8,-7,-6,-5,-4 --wave css --m 64 --pilot 20 $F512
run measured r2_chirp64 good real -10,-9,-8,-7,-6,-5,-4 --wave css --m 64 --pilot 20 $F512
run measured r2_dsss awgn genie -14.5,-14,-13.5,-13,-12.5 $DSSS $F512
run measured r2_dsss awgn real -14.5,-14,-13.5,-13,-12.5 $DSSS $F512
run measured r2_dsss good genie -13,-12,-11,-10,-9,-8,-7 $DSSS $F512
run measured ref0 awgn genie -17,-16.5,-16,-15.5,-15 $REF0
run measured ref0 awgn real -17,-16.5,-16,-15.5,-15 $REF0
run measured ref0 good genie $GOOD $REF0
run measured ref0 good real $GOOD $REF0
run measured ref0 moderate genie -12,-11,-10,-9,-8 $REF0
run measured ref0 poor genie -12,-11,-10,-9,-8 $REF0
run measured ref0csi poor genie -15,-14,-13,-12,-11 $REF0 --est genie
run measured ref1500 awgn genie -16,-15.5,-15,-14.5,-14,-13.5 $REF1500
run measured ref1500 good genie $GOOD $REF1500

# Ideal-metric code floors (no channel, no sync): the "code floor" column.
if [[ $GROUP == all || $GROUP == measured ]]; then
    f="$OUT/code_floor.txt"
    if [[ ! -s $f ]]; then
        {
            "$BIN/code_floor" --mode bpsk --air 1920 --ebn0 0.5,0.75,1,1.25 --jobs "$JOBS"
            "$BIN/code_floor" --mode bpsk --air 2240 --ebn0 0.25,0.5,0.75,1,1.25 --jobs "$JOBS"
            "$BIN/code_floor" --mode bpsk --air 960 --ebn0 1,1.25,1.5,1.75 --jobs "$JOBS"
            "$BIN/code_floor" --mode bpsk --air 1120 --ebn0 0.75,1,1.25,1.5,1.75 --jobs "$JOBS"
            "$BIN/code_floor" --mode ncm --m 16 --air 1920 --ebn0 4.75,5,5.25,5.5 --jobs "$JOBS"
            "$BIN/code_floor" --mode ncm --m 16 --air 960 --ebn0 3.5,4,4.5,5 --jobs "$JOBS"
            "$BIN/code_floor" --mode ncm --m 64 --air 1920 --ebn0 4.25,4.5,4.75,5 --jobs "$JOBS"
            "$BIN/code_floor" --mode ncm --m 64 --air 960 --ebn0 3,3.5,4,4.5 --jobs "$JOBS"
            "$BIN/code_floor" --mode ncm --m 64 --air 1800 --ebn0 4.25,4.5,4.75,5,5.25 --jobs "$JOBS"
            "$BIN/code_floor" --mode ncm --m 128 --air 1064 --ebn0 3,3.25,3.5,3.75,4 --jobs "$JOBS"
            "$BIN/code_floor" --mode ncm --m 256 --air 600 --ebn0 2.75,3,3.25,3.5 --jobs "$JOBS"
            "$BIN/code_floor" --mode ncm --m 64 --air 912 --ebn0 3,3.25,3.5,3.75,4 --jobs "$JOBS"
        } > "$f.part" 2>&1 && mv "$f.part" "$f"
    fi
fi
echo "full_curves: $GROUP done in $OUT"

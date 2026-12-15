#!/usr/bin/env bash
# The bottom-rung study's full FER curves: 200 frames a point, seeds 52201-52400 (frame f on seed
# 52201 + f), one file per arm x channel x sync. Usage:
#   tools/bottom_study/full_curves.sh BIN_DIR OUT_DIR [JOBS] [GROUP]
# BIN_DIR holds bottom_study and code_floor (cmake target names, tools/ in the build tree);
# GROUP is "pending" (the curves the Mac did not finish, default), "measured" (the ones it did,
# for a cross-check) or "all". Each output row: snr frames fails fer lo95 hi95 chirp_miss
# timing_rms cfo_rms passes iters rx_ms papr. Code floors go one file per code
# (code_floor_<mode><m>_<air>.txt, rows: ebn0 esn0 frames fails fer).
#
# The script plans every curve of every group first and refuses to run (exit 2) when one output
# file name would hold two different curves (another grid or other flags): a curve is skipped on a
# rerun only when its file already holds its whole grid, so two curves under one name would
# silently keep whichever ran first. A file is complete when every SNR of its grid has a row of
# 200 frames; after the runs every expected file is checked, the incomplete ones listed, and the
# script exits 1 if any is missing or short.
set -u
BIN=${1:?bin dir}
OUT=${2:?out dir}
JOBS=${3:-8}
GROUP=${4:-pending}
FRAMES=200
case $GROUP in pending|measured|all) ;; *) echo "full_curves: unknown group $GROUP" >&2; exit 2 ;; esac
mkdir -p "$OUT" || exit 2

# The plan: one line per curve, fields separated by '|': kind (bs: bottom_study, cf: code_floor),
# group, output file, grid, flags. Flags hold no '|' and no quoted spaces.
PLAN=$(mktemp "${TMPDIR:-/tmp}/full_curves_plan.XXXXXX") || exit 2
trap 'rm -f "$PLAN"' EXIT

run() {  # run GROUP NAME CHANNEL SYNC SNRS ARGS...
    local group=$1 name=$2 ch=$3 sy=$4 snrs=$5
    shift 5
    printf 'bs|%s|%s|%s|%s\n' "$group" "$OUT/${name}_${ch}_${sy}.txt" "$snrs" \
        "$* --channel $ch --sync $sy" >> "$PLAN"
}
floor() {  # floor NAME EBN0S ARGS...: one code_floor curve, group measured
    local name=$1 grid=$2
    shift 2
    printf 'cf|measured|%s|%s|%s\n' "$OUT/code_floor_${name}.txt" "$grid" "$*" >> "$PLAN"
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
# Named <arm>w ("wide grid"): the measured group's ref0 / ref1500 curves (§4) ran on narrower
# grids under the plain names, and one name must hold one curve.
for arm in REF0 REF750 REF1500; do
    a=${!arm}; n=$(echo "$arm" | tr 'A-Z' 'a-z')w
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
floor bpsk_1920 0.5,0.75,1,1.25 --mode bpsk --air 1920
floor bpsk_2240 0.25,0.5,0.75,1,1.25 --mode bpsk --air 2240
floor bpsk_960 1,1.25,1.5,1.75 --mode bpsk --air 960
floor bpsk_1120 0.75,1,1.25,1.5,1.75 --mode bpsk --air 1120
floor ncm16_1920 4.75,5,5.25,5.5 --mode ncm --m 16 --air 1920
floor ncm16_960 3.5,4,4.5,5 --mode ncm --m 16 --air 960
floor ncm64_1920 4.25,4.5,4.75,5 --mode ncm --m 64 --air 1920
floor ncm64_960 3,3.5,4,4.5 --mode ncm --m 64 --air 960
floor ncm64_1800 4.25,4.5,4.75,5,5.25 --mode ncm --m 64 --air 1800
floor ncm128_1064 3,3.25,3.5,3.75,4 --mode ncm --m 128 --air 1064
floor ncm256_600 2.75,3,3.25,3.5 --mode ncm --m 256 --air 600
floor ncm64_912 3,3.25,3.5,3.75,4 --mode ncm --m 64 --air 912

# ---- the plan's checks, the runs, the verification ----
# One name, one curve: the same file planned twice must carry the same grid and flags (an exact
# repeat is run once); anything else is a collision, refused before any run.
COLLISIONS=$(awk -F'|' '{ key = $3; sig = $4 "|" $5
    if (key in seen && seen[key] != sig) print key ":\n    " seen[key] "\n    " sig
    else seen[key] = sig }' "$PLAN")
if [[ -n $COLLISIONS ]]; then
    echo "full_curves: one output name planned for different curves, nothing run:" >&2
    printf '%s\n' "$COLLISIONS" >&2
    exit 2
fi

# The SNRs of a grid (comma list) that the file lacks: no row, or a row of fewer than FRAMES
# frames. bottom_study rows hold the frames in field 2, code_floor rows in field 3.
missing() {  # missing KIND FILE GRID
    local col=2
    [[ $1 == cf ]] && col=3
    if [[ ! -s $2 ]]; then echo "${3//,/ }"; return; fi
    awk -v grid="$3" -v col="$col" -v want="$FRAMES" '
        !/^#/ && NF >= col { for (i = 1; i <= ng; i++) if ($1 + 0 == g[i] + 0 && $col + 0 == want) ok[i] = 1 }
        BEGIN { ng = split(grid, g, ",") }
        END { s = ""; for (i = 1; i <= ng; i++) if (!(i in ok)) s = s (s == "" ? "" : " ") g[i]; print s }' "$2"
}

# Selected and unique, in plan order.
SELECTED=$(awk -F'|' -v grp="$GROUP" '(grp == "all" || $2 == grp) && !($3 in done) { done[$3] = 1; print }' "$PLAN")
FAILED_RUNS=0
while IFS='|' read -r kind group out grid flags; do
    [[ -z $kind ]] && continue
    [[ -z $(missing "$kind" "$out" "$grid") ]] && continue  # complete: skip
    if [[ $kind == bs ]]; then
        # shellcheck disable=SC2086  # flags are plain words
        "$BIN/bottom_study" $flags --snr "$grid" --frames "$FRAMES" --seed0 52201 --jobs "$JOBS" \
            > "$out.part" 2>&1 && mv "$out.part" "$out" || FAILED_RUNS=$((FAILED_RUNS + 1))
    else
        # shellcheck disable=SC2086
        "$BIN/code_floor" $flags --ebn0 "$grid" --frames "$FRAMES" --jobs "$JOBS" \
            > "$out.part" 2>&1 && mv "$out.part" "$out" || FAILED_RUNS=$((FAILED_RUNS + 1))
    fi
done <<< "$SELECTED"

TOTAL=0
BAD=0
while IFS='|' read -r kind group out grid flags; do
    [[ -z $kind ]] && continue
    TOTAL=$((TOTAL + 1))
    lack=$(missing "$kind" "$out" "$grid")
    if [[ -n $lack ]]; then
        BAD=$((BAD + 1))
        if [[ -s $out ]]; then
            echo "INCOMPLETE $out: no $FRAMES-frame row at $lack" >&2
        elif [[ -e $out.part ]]; then
            echo "FAILED     $out (see $out.part)" >&2
        else
            echo "MISSING    $out" >&2
        fi
    fi
done <<< "$SELECTED"
if (( BAD > 0 )); then
    echo "full_curves: $GROUP NOT done in $OUT: $BAD of $TOTAL curves incomplete ($FAILED_RUNS runs failed this time)" >&2
    exit 1
fi
echo "full_curves: $GROUP done in $OUT: all $TOTAL curves complete, $FRAMES frames at every point"

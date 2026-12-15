#!/bin/zsh
# Final 200-frame points, seeds 52201-52400. Binary: scratch branch v2-study-bottom-rung.
B=/private/tmp/claude-501/s/488266936879/scratchpad/wt-bottom-study/build/tools/bottom_study
cd /private/tmp/claude-501/s/488266936879/scratchpad/bottom_study/final
run() { # name channel sync snrs args...
  local name=$1 ch=$2 sy=$3 snrs=$4; shift 4
  $B "$@" --channel $ch --sync $sy --snr $snrs --frames 200 --seed0 52201 --jobs 10 > ${name}_${ch}_${sy}.txt 2>&1
}
typeset -A W
W[fsk16]="--wave fsk16"
W[fsk16id]="--wave fsk16 --passes 4"
W[chirp64]="--wave css --m 64 --pilot 16"
W[chirp64id]="--wave css --m 64 --pilot 16 --passes 4"
W[chirp128]="--wave css --m 128 --pilot 20"
W[chirp256]="--wave css --m 256 --pilot 16"
W[fsk64]="--wave mfsk --m 64 --pilot 0"
W[dsss]="--wave dsss --sf 8 --pilot 8 --passes 3"
typeset -A A G M
A[fsk16]=-13.5,-13,-12.5,-12,-11.5;   G[fsk16]=-11,-10,-9,-8,-7,-6,-5;  M[fsk16]=-12,-11,-10,-9,-8
A[fsk16id]=-14,-13.5,-13,-12.5,-12;   G[fsk16id]=-12,-11,-10,-9,-8,-7,-6
A[chirp64]=-13.5,-13,-12.5,-12,-11.5; G[chirp64]=-11,-10,-9,-8,-7,-6,-5
A[chirp64id]=-14,-13.5,-13,-12.5,-12; G[chirp64id]=-12,-11,-10,-9,-8,-7,-6
A[chirp128]=-15,-14.5,-14,-13.5,-13;  G[chirp128]=-12,-11,-10,-9,-8,-7,-6; M[chirp128]=-12,-11,-10,-9,-8
A[chirp256]=-15.5,-15,-14.5,-14,-13.5; G[chirp256]=-11,-10,-9,-8,-7,-6,-5
A[fsk64]=-14,-13.5,-13,-12.5,-12;     G[fsk64]=-12,-11,-10,-9,-8,-7,-6; M[fsk64]=-12,-11,-10,-9,-8
A[dsss]=-17,-16.5,-16,-15.5,-15;      G[dsss]=-14,-13,-12,-11,-10,-9,-8; M[dsss]=-15,-14,-13,-12,-11
for w in fsk16 dsss fsk16id chirp64 chirp64id chirp128 chirp256 fsk64; do
  for sy in genie real; do
    run $w awgn $sy ${A[$w]} ${=W[$w]}
    run $w good $sy ${G[$w]} ${=W[$w]}
  done
done
for w in fsk16 dsss chirp128 fsk64; do
  for ch in moderate poor; do
    run $w $ch genie ${M[$w]} ${=W[$w]}
  done
done
for w in fsk16 dsss; do
  for ch in moderate poor; do
    run $w $ch real ${M[$w]} ${=W[$w]}
  done
done
# 94 bps
run r2_fsk16 awgn genie -11.5,-11,-10.5,-10,-9.5 --wave fsk16 --rate-den 2
run r2_fsk16 awgn real -11.5,-11,-10.5,-10,-9.5 --wave fsk16 --rate-den 2
run r2_fsk16 good genie -10,-9,-8,-7,-6,-5,-4,-3 --wave fsk16 --rate-den 2
run r2_fsk16 good real -10,-9,-8,-7,-6,-5,-4,-3 --wave fsk16 --rate-den 2
run r2_fsk16id awgn genie -12,-11.5,-11,-10.5,-10 --wave fsk16 --rate-den 2 --passes 4
run r2_fsk16id good genie -10,-9,-8,-7,-6,-5,-4 --wave fsk16 --rate-den 2 --passes 4
run r2_chirp64 awgn genie -12.5,-12,-11.5,-11,-10.5 --wave css --m 64 --pilot 20 --frame-s 5.12
run r2_chirp64 awgn real -12.5,-12,-11.5,-11,-10.5 --wave css --m 64 --pilot 20 --frame-s 5.12
run r2_chirp64 good genie -10,-9,-8,-7,-6,-5,-4 --wave css --m 64 --pilot 20 --frame-s 5.12
run r2_chirp64 good real -10,-9,-8,-7,-6,-5,-4 --wave css --m 64 --pilot 20 --frame-s 5.12
run r2_dsss awgn genie -14.5,-14,-13.5,-13,-12.5 --wave dsss --sf 8 --pilot 8 --passes 3 --frame-s 5.12
run r2_dsss awgn real -14.5,-14,-13.5,-13,-12.5 --wave dsss --sf 8 --pilot 8 --passes 3 --frame-s 5.12
run r2_dsss good genie -13,-12,-11,-10,-9,-8,-7 --wave dsss --sf 8 --pilot 8 --passes 3 --frame-s 5.12
run r2_dsss good real -13,-12,-11,-10,-9,-8,-7 --wave dsss --sf 8 --pilot 8 --passes 3 --frame-s 5.12
for ch in moderate poor; do
  run r2_fsk16 $ch genie -10,-9,-8,-7,-6 --wave fsk16 --rate-den 2
  run r2_dsss $ch genie -13,-12,-11,-10,-9 --wave dsss --sf 8 --pilot 8 --passes 3 --frame-s 5.12
done
echo BATCH DONE

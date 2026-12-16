#!/bin/bash
# Pi 5 re-read timing (scratch). One process per point, --jobs 1, so the timers are single-threaded.
B=${1:-$HOME/v2-timing/build-rel/tools/ofdm_fer}
OUT=${2:-$HOME/pi_timing.txt}
: > "$OUT"
point() {  # label, then ofdm_fer args
    local label=$1; shift
    local start=$(date +%s.%N)
    local row=$("$B" "$@" --jobs 1 2>/tmp/pt_err.txt | grep '^|' | tail -1)
    local end=$(date +%s.%N)
    echo "$label | wall $(echo "$end - $start" | bc) s | $(grep TIMING /tmp/pt_err.txt) | $row" >> "$OUT"
}
for snr in 18 22 26; do
  point "wide r13 poor ${snr}dB resoft" --rung 13 --snr-db $snr --fading poor --frames 100 --estimate resoft
done
point "wide r13 poor 12dB resoft (all fail)" --rung 13 --snr-db 12 --fading poor --frames 100 --estimate resoft
point "wide r13 poor 22dB read" --rung 13 --snr-db 22 --fading poor --frames 100
point "wide r4 poor 0dB resoft" --rung 4 --snr-db 0 --fading poor --frames 100 --estimate resoft
point "narrow r13 poor 22dB resoft" --rung 13 --snr-db 22 --fading poor --frames 100 --estimate resoft --geometry narrow
point "narrow r13 poor 12dB resoft (all fail)" --rung 13 --snr-db 12 --fading poor --frames 100 --estimate resoft --geometry narrow
echo DONE >> "$OUT"

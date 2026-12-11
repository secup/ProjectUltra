# Inherited-threshold re-measure on the fixed simulator (2026-12-11)

Build: `truth-align` 1d51f0b0, MSVC Release (Windows). Measurement only: no production code changed.
SNR is the dial (in-band, 3 kHz, peak-limited TX: every burst at the same 0.5 peak, as OTASim
`--tx-model hardware`). CFO 7.3 Hz throughout. Raw outputs and scripts are kept on the Windows box
(listed at the end); the tables below are copied from them.

## Summary

| item | catalog / constant | measured | verdict |
|---|---|---|---|
| 16-FSK / 16-FSK-F crossover, AWGN | `kMfskCrossoverAwgnDb` -11 | goodput crossover **-12.2** dB (50 % points -14.0 / -12.1) | constant 1.2 dB high: between -12.2 and -11 16-FSK is picked where 16-FSK-F carries more (16-FSK-F 70 % at -12, 100 % at -11) |
| crossover, fading | `kMfskCrossoverFadingDb` -12 | Good **-10.5**, Moderate **-9.5** dB | constant 1.5-2.5 dB low: between -12 and -10.5 (Good) / -9.5 (Moderate) 16-FSK-F is picked where 16-FSK carries more |
| 16-FSK up_margin (to 16-FSK-F) | 3.0 dB | 50-to-50 gap AWGN **1.9**, Good **3.0**, Moderate **3.4** | right on fading, 1.1 dB conservative on AWGN |
| `kFadingAwgnMax` on the OFDM LTS index | 0.13 | AWGN max 0.116 (p90 <= 0.068); fading min 0.116 (Good) / 0.000 once (Moderate); <= 1 frame per cell on the wrong side | holds |
| `kFadingAwgnMax` on the MC-DPSK CONNECT index | 0.13 (code comment: AWGN 0.08-0.11) | DBPSK CONNECT AWGN median 0.138 at 0 dB, 62 % of readings >= 0.13; 13 % at 5 dB | the comment's 0.08-0.11 holds only from ~10 dB (and for the 16-FSK CONNECT from 0 dB) - but see the entry shrink below |
| entry boundary as applied (0.13 + 0.129/sqrt(N_eff), N_eff = 1: 0.259) | - | AWGN above it once (0.260, 1 of 14 decoded at -3 dB); ITU Good below it on 1.5-13 % of CONNECTs from 0 dB up (25 % of 36 at -3 dB); Moderate <= 1.6 % | the error sits on the fading side: a Good channel classed AWGN |
| `evm_eta_db`, fading | catalog | within +-0.25 dB on every rung from QPSK R2/3 up, except 32QAM R2/3 -0.35/-0.40; QPSK R1/4 +0.45/+0.76, QPSK R1/2 +0.47/+0.58 | two low rungs read high on fading |
| `mi_gap_bits`, fading | joint fit | fading gap = catalog - 0.004 .. + 0.053 bit (+0.04..+0.05 on QPSK R2/3-R3/4 Moderate, 16QAM R2/3, 64QAM R2/3) | as the catalog note says ("fading needs 0.02-0.05 bit more than AWGN"); 64QAM R2/3 at the top of that range |

## 1. 16-FSK vs 16-FSK-F (`tools/lowsnr_floor`, peak-limited TX)

`LOW_ONLY="16FSK  R1/4"` / `LOW_ONLY=16FSK-F`, `LOW_SNRS=-16..-6` (and -5..0 on Good/Moderate,
where 16-FSK-F had not reached 90 %), `--trials 20`, `--seed-base 0/1000/2000` (60 frames per cell).
The compact DATA frame, one turbo codeword of 3 x 648 air bits (16-FSK-F: 976 air bits), air 11.76 s
and 6.60 s. 50 % and 90 % points: logit interpolation between the bracketing dial points of the
pooled curve.

```
dial SNR (dB): decoded / trials per seed base (20 each) and pooled; 16-FSK R1/4 and 16-FSK-F R1/4, peak-limited TX, 7.3 Hz

awgn 16-FSK R1/4:  50% at -14.01 dB, 90% at -13.69 dB
  dial    -16   -15   -14   -13   -12   -11   -10    -9    -8    -7    -6
  sb0        0     0    10    20    20    20    20    20    20    20    20
  sb1000     0     0    11    20    20    20    20    20    20    20    20
  sb2000     0     0    10    20    20    20    20    20    20    20    20
  pooled   0%    0%   52%  100%  100%  100%  100%  100%  100%  100%  100%

awgn 16-FSK-F R1/4:  50% at -12.11 dB, 90% at -11.78 dB
  dial    -16   -15   -14   -13   -12   -11   -10    -9    -8    -7    -6
  sb0        0     0     0     0    16    20    20    20    20    20    20
  sb1000     0     0     0     0    13    20    20    20    20    20    20
  sb2000     0     0     0     0    13    20    20    20    20    20    20
  pooled   0%    0%    0%    0%   70%  100%  100%  100%  100%  100%  100%

good 16-FSK R1/4:  50% at -13.32 dB, 90% at -9.38 dB
  dial    -16   -15   -14   -13   -12   -11   -10    -9    -8    -7    -6    -5    -4    -3    -2    -1     0
  sb0        0     4     9    12    11    16    16    19    20    19    20    20    20    20    20    20    20
  sb1000     0     3     7    13    13    14    17    18    19    19    19    20    20    20    20    20    18
  sb2000     1     4     2    11    15    13    19    18    20    20    20    20    20    20    20    20    20
  pooled   2%   18%   30%   60%   65%   72%   87%   92%   98%   97%   98%  100%  100%  100%  100%  100%   97%

good 16-FSK-F R1/4:  50% at -10.28 dB, 90% at -5.33 dB
  dial    -16   -15   -14   -13   -12   -11   -10    -9    -8    -7    -6    -5    -4    -3    -2    -1     0
  sb0        0     1     1     5     3     5    11    16    15    16    15    19    19    20    20    20    20
  sb1000     0     0     1     5     4     4    11    13    14    18    16    20    20    19    20    20    18
  sb2000     0     2     1     7     6     9    13    12    13    19    16    17    18    19    20    20    20
  pooled   0%    5%    5%   28%   22%   30%   58%   68%   70%   88%   78%   93%   95%   97%  100%  100%   97%

moderate 16-FSK R1/4:  50% at -13.06 dB, 90% at -11.22 dB
  dial    -16   -15   -14   -13   -12   -11   -10    -9    -8    -7    -6    -5    -4    -3    -2    -1     0
  sb0        0     0     3     9    16    17    19    20    20    20    20    20    20    20    20    20    20
  sb1000     0     0     1    11    14    18    20    20    20    19    20    20    19    19    20    20    20
  sb2000     0     1     2    12    19    20    19    19    20    20    20    20    20    20    20    20    20
  pooled   0%    2%   10%   53%   82%   92%   97%   98%  100%   98%  100%  100%   98%   98%  100%  100%  100%

moderate 16-FSK-F R1/4:  50% at -9.7 dB, 90% at -8.12 dB
  dial    -16   -15   -14   -13   -12   -11   -10    -9    -8    -7    -6    -5    -4    -3    -2    -1     0
  sb0        0     0     0     0     4     4     9    15    18    19    20    20    20    20    20    20    20
  sb1000     0     0     0     1     2     5     8    10    18    19    20    20    19    19    20    20    20
  sb2000     0     0     0     1     3     9     8    16    19    18    20    20    20    20    20    20    20
  pooled   0%    0%    0%    3%   15%   30%   42%   68%   92%   93%  100%  100%   98%   98%  100%  100%  100%

Summary: 50 %-to-50 % gap (16-FSK-F minus 16-FSK) = what up_margin 3.0 dB should be; 90 % points
  awgn      16-FSK 50/90 -14.01/-13.69   16-FSK-F 50/90 -12.11/-11.78   gap50 +1.90  gap90 +1.91
  good      16-FSK 50/90 -13.32/-9.38   16-FSK-F 50/90 -10.28/-5.33   gap50 +3.04  gap90 +4.06
  moderate  16-FSK 50/90 -13.06/-11.22   16-FSK-F 50/90 -9.70/-8.12   gap50 +3.36  gap90 +3.10

awgn      goodput crossover (16-FSK-F carries more above): -12.20 dB dial   -16:S -15:S -14:S -13:S -12:F -11:F -10:F -9:F -8:F -7:F -6:F
good      goodput crossover (16-FSK-F carries more above): -10.49 dB dial   -16:S -15:S -14:S -13:S -12:S -11:S -10:F -9:F -8:F -7:F -6:F -5:F -4:F -3:F -2:F -1:F 0:F
moderate  goodput crossover (16-FSK-F carries more above): -9.51 dB dial   -16:S -15:S -14:S -13:S -12:S -11:S -10:S -9:F -8:F -7:F -6:F -5:F -4:F -3:F -2:F -1:F 0:F
crossover with the data-only time ratio 2:1 (a burst's chirp shared): F carries more where P_F > 0.5 P_S
awgn      -12.29 dB dial
good      -10.72 dB dial
moderate  -9.74 dB dial
```

Goodput crossover: where 16-FSK-F's frames per second (P_F / 6.60 s) overtake 16-FSK's (P_S / 11.76 s);
the second line takes the pure 2:1 data-time ratio (a burst's chirp shared), it moves the crossover
by <= 0.25 dB. The 16-FSK-F Good curve is ragged (-7: 88 %, -6: 78 %, at 60 frames the 1-sigma is
~5 %), so its 90 % point (-5.3) is the least certain number here; the 50 % points are firm.

The constants are applied on the channel SNR (`selectLadderRungOnChannel`, INV-SNR-SCALE-001), which
is what the dial is here. The receiver's 16-FSK reading runs ~5.4 dB under the dial at these levels
(the `reading:` column: -19.4 at dial -14), the peak-vs-average scale of a constant-envelope TX.

## 2. Fading index vs `kFadingAwgnMax` 0.13

### 2a. OFDM LTS index (`tools/fading_index_sweep --waveform wide`, 5 seeds x 24 frames)

As on 2026-12-05. Nothing is published below 0 dB (no frame decodes), by design.

```
OFDM LTS fading index (decoder-published), wideband, 5 seeds x 24 frames; boundary kFadingAwgnMax 0.13
cell              frames pub  median   p10    p90    min    max   wrong-side
awgn       -6 dB    120   0
awgn       -3 dB    120   0
awgn       +0 dB    120   0
awgn       +3 dB    120  106   0.000  0.000  0.068  0.000  0.105  0/106
awgn       +5 dB    120  115   0.000  0.000  0.052  0.000  0.116  0/115
awgn      +10 dB    120  120   0.000  0.000  0.032  0.000  0.069  0/120
awgn      +15 dB    120  120   0.000  0.000  0.020  0.000  0.043  0/120
awgn      +20 dB    120  120   0.005  0.000  0.014  0.000  0.028  0/120
good       -6 dB    120   0
good       -3 dB    120   0
good       +0 dB    120    7   0.256  0.246  0.286  0.246  0.286  0/7
good       +3 dB    120   70   0.327  0.234  0.357  0.116  0.366  1/70
good       +5 dB    120   98   0.285  0.233  0.372  0.150  0.425  0/98
good      +10 dB    120  114   0.297  0.237  0.403  0.167  0.499  0/114
good      +15 dB    120  117   0.289  0.235  0.405  0.169  0.783  0/117
good      +20 dB    120  118   0.289  0.231  0.415  0.186  0.865  0/118
moderate   -6 dB    120   0
moderate   -3 dB    120   0
moderate   +0 dB    120   14   0.285  0.140  0.312  0.140  0.312  0/14
moderate   +3 dB    120   68   0.299  0.158  0.458  0.141  0.474  0/68
moderate   +5 dB    120   98   0.300  0.167  0.404  0.129  0.456  1/98
moderate  +10 dB    120  117   0.310  0.191  0.388  0.117  0.544  1/117
moderate  +15 dB    120  120   0.311  0.195  0.394  0.000  0.682  1/120
moderate  +20 dB    120  119   0.308  0.203  0.394  0.123  0.933  1/119
```

### 2b. MC-DPSK CONNECT index (`tools/lowsnr_floor --connect`)

The 2026-12-05 numbers in the `kFadingAwgnMax` comment (AWGN 0.08-0.11, Good/Moderate 0.39-0.61) are
this index. `lowsnr_floor --connect` ignores `--seed-base` (every run repeats the same 30 trials) and
prints only mean +- sd, so for the tails a local, uncommitted patch honoured the seed base and printed
each decoded CONNECT's reading: 5 seed bases x 40 trials, 200 CONNECTs sent per cell, both CONNECT
frames (the first: DBPSK R1/4 x2; a retry: 16-FSK R1/2 x1).

```
MC-DPSK CONNECT fading index, one reading per decoded CONNECT, 5 seed bases x 40 trials (200 sent per cell)
wrong-side at the raw boundary 0.13 and at 0.259 (= 0.13 + 0.129/sqrt(1): a first-try handshake, N_eff = 1)
ch       frame   dial  n    median  p05    p10    p90    p95    min    max   wrong@0.13  wrong@0.259
awgn     dbpsk    -6   0
awgn     dbpsk    -3   14  0.176  0.077  0.077  0.254  0.254  0.065  0.260   10 (71.4%)    1 ( 7.1%)
awgn     dbpsk    +0  193  0.138  0.084  0.092  0.192  0.200  0.057  0.250  120 (62.2%)    0 ( 0.0%)
awgn     dbpsk    +5  200  0.102  0.068  0.074  0.136  0.143  0.055  0.158   26 (13.0%)    0 ( 0.0%)
awgn     dbpsk   +10  200  0.088  0.070  0.073  0.107  0.111  0.053  0.134    1 ( 0.5%)    0 ( 0.0%)
awgn     dbpsk   +20  200  0.089  0.084  0.085  0.093  0.094  0.081  0.099    0 ( 0.0%)    0 ( 0.0%)
awgn     fsk      -6  200  0.078  0.000  0.018  0.130  0.141  0.000  0.219   21 (10.5%)    0 ( 0.0%)
awgn     fsk      -3  200  0.088  0.032  0.043  0.119  0.131  0.000  0.142   12 ( 6.0%)    0 ( 0.0%)
awgn     fsk      +0  200  0.091  0.057  0.071  0.110  0.112  0.034  0.120    0 ( 0.0%)    0 ( 0.0%)
awgn     fsk      +5  200  0.092  0.079  0.081  0.100  0.103  0.074  0.112    0 ( 0.0%)    0 ( 0.0%)
awgn     fsk     +10  200  0.090  0.084  0.085  0.095  0.096  0.081  0.099    0 ( 0.0%)    0 ( 0.0%)
awgn     fsk     +20  200  0.090  0.088  0.089  0.091  0.092  0.087  0.093    0 ( 0.0%)    0 ( 0.0%)
good     dbpsk    -6    2  0.292  0.131  0.131  0.453  0.453  0.131  0.453    0 ( 0.0%)    1 (50.0%)
good     dbpsk    -3   36  0.317  0.190  0.204  0.444  0.447  0.157  1.296    0 ( 0.0%)    9 (25.0%)
good     dbpsk    +0  110  0.371  0.237  0.254  0.522  0.563  0.144  0.652    0 ( 0.0%)   14 (12.7%)
good     dbpsk    +5  192  0.440  0.275  0.299  0.562  0.600  0.154  0.754    0 ( 0.0%)    8 ( 4.2%)
good     dbpsk   +10  198  0.489  0.288  0.326  0.634  0.669  0.150  0.720    0 ( 0.0%)    7 ( 3.5%)
good     dbpsk   +20  200  0.530  0.302  0.354  0.676  0.692  0.141  0.803    0 ( 0.0%)    8 ( 4.0%)
good     fsk      -6  172  0.426  0.100  0.217  0.621  0.642  0.000  0.785   12 ( 7.0%)   22 (12.8%)
good     fsk      -3  190  0.512  0.256  0.325  0.721  0.767  0.162  1.003    0 ( 0.0%)   10 ( 5.3%)
good     fsk      +0  198  0.570  0.316  0.408  0.802  0.873  0.189  1.033    0 ( 0.0%)    5 ( 2.5%)
good     fsk      +5  198  0.578  0.343  0.390  0.847  0.924  0.162  1.113    0 ( 0.0%)    3 ( 1.5%)
good     fsk     +10  200  0.601  0.334  0.415  0.904  0.967  0.175  1.341    0 ( 0.0%)    3 ( 1.5%)
good     fsk     +20  199  0.639  0.374  0.428  0.880  0.965  0.133  1.183    0 ( 0.0%)    4 ( 2.0%)
moderate dbpsk    -6   0
moderate dbpsk    -3    3  0.425  0.388  0.388  0.431  0.431  0.388  0.431    0 ( 0.0%)    0 ( 0.0%)
moderate dbpsk    +0   59  0.485  0.365  0.381  0.552  0.566  0.308  0.644    0 ( 0.0%)    0 ( 0.0%)
moderate dbpsk    +5  191  0.514  0.421  0.437  0.628  0.673  0.367  0.816    0 ( 0.0%)    0 ( 0.0%)
moderate dbpsk   +10  200  0.546  0.418  0.440  0.656  0.702  0.373  0.814    0 ( 0.0%)    0 ( 0.0%)
moderate dbpsk   +20  200  0.550  0.398  0.437  0.680  0.724  0.324  0.836    0 ( 0.0%)    0 ( 0.0%)
moderate fsk      -6  185  0.512  0.323  0.373  0.668  0.694  0.136  0.893    0 ( 0.0%)    3 ( 1.6%)
moderate fsk      -3  196  0.588  0.401  0.432  0.804  0.840  0.249  1.044    0 ( 0.0%)    1 ( 0.5%)
moderate fsk      +0  198  0.657  0.462  0.506  0.871  0.942  0.353  1.408    0 ( 0.0%)    0 ( 0.0%)
moderate fsk      +5  195  0.656  0.478  0.504  0.837  0.920  0.363  1.228    0 ( 0.0%)    0 ( 0.0%)
moderate fsk     +10  194  0.664  0.473  0.508  0.865  0.921  0.395  1.132    0 ( 0.0%)    0 ( 0.0%)
moderate fsk     +20  196  0.667  0.476  0.499  0.898  0.996  0.342  1.254    0 ( 0.0%)    0 ( 0.0%)

balanced-error boundary on the raw single-CONNECT reading (AWGN vs Good+Moderate, each SNR cell weighted equally)
  dbpsk  dial>=-6: best 0.260 (AWGN err 0.0%, fading err 9.0%)   at 0.13: 29.4/0.0%   at 0.259: 1.4/9.0%
  dbpsk  dial>=+0: best 0.213 (AWGN err 0.4%, fading err 1.2%)   at 0.13: 18.9/0.0%   at 0.259: 0.0/3.1%
  dbpsk  dial>=+5: best 0.158 (AWGN err 0.0%, fading err 0.3%)   at 0.13: 4.5/0.0%   at 0.259: 0.0/2.0%
  fsk    dial>=-6: best 0.162 (AWGN err 0.2%, fading err 0.7%)   at 0.13: 2.7/0.6%   at 0.259: 0.0/2.3%
  fsk    dial>=+0: best 0.120 (AWGN err 0.0%, fading err 0.0%)   at 0.13: 0.0/0.0%   at 0.259: 0.0/0.9%
  fsk    dial>=+5: best 0.113 (AWGN err 0.0%, fading err 0.0%)   at 0.13: 0.0/0.0%   at 0.259: 0.0/0.8%
  both   dial>=-6: best 0.260 (AWGN err 0.0%, fading err 5.5%)   at 0.13: 14.9/0.3%   at 0.259: 0.6/5.5%
  both   dial>=+0: best 0.213 (AWGN err 0.2%, fading err 0.8%)   at 0.13: 9.5/0.0%   at 0.259: 0.0/2.0%
  both   dial>=+5: best 0.158 (AWGN err 0.0%, fading err 0.2%)   at 0.13: 2.3/0.0%   at 0.259: 0.0/1.4%
```

Two observations for the owner of `connection_policy_connect_snr.hpp` (frozen, not touched):
- The entry never compares the raw reading to 0.13: `entryClassificationFadingIndex` subtracts
  `kConnectFadingSigmaGood / sqrt(N_eff)` first. That shrink was sized (0.129, July) for the
  Good/Moderate boundary, to lean toward Good; since 2026-12-06 the index classes only AWGN vs fading,
  so the same shrink now leans toward AWGN. With N_eff = 1 the effective raw boundary is 0.259, which
  is close to the balanced-error boundary of the low-SNR DBPSK CONNECT (0.21-0.26) and well above the
  16-FSK CONNECT's (0.11-0.16).
- The DBPSK CONNECT's AWGN reading rises toward the noise (median 0.138 at 0 dB, 0.176 at -3); the
  16-FSK CONNECT's does not (0.078-0.092 at every SNR). One boundary for both frames costs whichever
  side it is not sized for.

## 3. `evm_eta_db` and `mi_gap_bits` on fading (`measure_ack_fer --config burst_chunk --frame-log`)

The enabled wideband rungs (QPSK R1/4-R3/4, 8PSK R2/3, 16QAM R2/3 and R3/4, 32QAM R2/3, 64QAM R2/3 and
R3/4), ITU Good and ITU Moderate, `--geometry production --cfo-hz 7.3`, 6 dial points 1 dB apart
around each rung's Good theta (QPSK R1/4 and R1/2 extended down to -3 / 0 dB to bracket their
waterfall), 5 seeds (11, 23, 37, 53, 71) x 12 burst groups per point. 600 + 70 runs.

Fits, on the burst groups as the selector models them (a group's frames are interleaved, so every
frame of a group shares its decode count):
- eta: the selector's own model, P_group = mean_f logistic(3 (e_f - eta)) (`kEvmDecodeSlopePerDb`
  3/dB), binomial ML over eta on (decoded of frames). Compared to the catalog's `evm_eta_db`.
- 50 % / 90 %: decoded fraction vs the group's mean pooled EVM, logistic with a free slope.
- MI gap: P = mean_f logistic((I_m(eff_f) - R - gap) / 0.012), I_m the BICM MI per coded bit at the
  frame's effective SNR for the rung's constellation (`bicm_mi_table.hpp`, interpolated as
  `miPerBit`), binomial ML over gap. `resid` = mean(measured - predicted) group fraction at the fit.

```
rung        ch        groups | eta(sel. model,3/dB) cat_eta  d_eta | group-mean EVM 50%  90%  slope | MI gap  cat_gap  d_gap  resid | decoded% by dial SNR
qpsk r1_4   good        298 |     4.25              3.80  +0.45 |     4.67         5.09   5.2 | +0.122  0.090  +0.032 +0.001 | -3:100 -2:94 -1:80 0:91 1:92 2:94 3:95 4:98 5:96 6:98 7:98
qpsk r1_4   moderate    336 |     4.56              3.80  +0.76 |     4.70         5.70   2.2 | +0.124  0.090  +0.034 +0.000 | -2:25 -1:44 0:66 1:72 2:76 3:85 4:89 5:92 6:94 7:96
qpsk r1_2   good        250 |     5.17              4.70  +0.47 |     5.29         6.58   1.7 | +0.060  0.050  +0.010 -0.001 | 0:100 1:50 2:57 3:63 4:74 5:81 6:89 7:92 8:96 9:96
qpsk r1_2   moderate    273 |     5.28              4.70  +0.58 |     5.42         6.57   1.9 | +0.085  0.050  +0.035 +0.004 | 1:19 2:42 3:60 4:66 5:80 6:86 7:89 8:93 9:96
qpsk r2_3   good        229 |     6.14              6.05  +0.09 |     6.21         7.90   1.3 | +0.049  0.040  +0.009 -0.003 | 6:66 7:72 8:85 9:90 10:89 11:93
qpsk r2_3   moderate    248 |     6.20              6.05  +0.15 |     6.26         7.83   1.4 | +0.087  0.040  +0.047 -0.000 | 6:57 7:70 8:81 9:85 10:92 11:92
qpsk r3_4   good        254 |     6.85              6.65  +0.20 |     6.85         8.85   1.1 | +0.034  0.035  -0.001 -0.004 | 8:68 9:80 10:82 11:86 12:91 13:94
qpsk r3_4   moderate    265 |     6.79              6.65  +0.14 |     6.76         8.59   1.2 | +0.075  0.035  +0.040 +0.003 | 8:63 9:77 10:84 11:90 12:93 13:93
qam8 r2_3   good        254 |     9.01              9.10  -0.09 |     9.11        10.94   1.2 | +0.051  0.055  -0.004 -0.005 | 10:68 11:76 12:82 13:88 14:91 15:94
qam8 r2_3   moderate    270 |     9.01              9.10  -0.09 |     9.10        10.67   1.4 | +0.065  0.055  +0.010 -0.001 | 10:62 11:75 12:81 13:87 14:93 15:94
qam16 r2_3  good        241 |    11.80             11.75  +0.05 |    11.85        13.54   1.3 | +0.081  0.040  +0.041 -0.001 | 12:64 13:75 14:82 15:85 16:89 17:94
qam16 r2_3  moderate    251 |    11.68             11.75  -0.07 |    11.71        13.17   1.5 | +0.086  0.040  +0.046 +0.004 | 12:56 13:68 14:78 15:83 16:88 17:93
qam16 r3_4  good        252 |    12.49             12.30  +0.19 |    12.46        14.46   1.1 | +0.053  0.035  +0.018 -0.006 | 14:64 15:77 16:84 17:86 18:91 19:93
qam16 r3_4  moderate    257 |    12.33             12.30  +0.03 |    12.34        14.03   1.3 | +0.066  0.035  +0.031 -0.001 | 14:60 15:69 16:77 17:84 18:88 19:92
qam32 r2_3  good        281 |    15.15             15.50  -0.35 |    15.19        16.88   1.3 | +0.076  0.050  +0.026 -0.004 | 16:60 17:70 18:79 19:85 20:91 21:93
qam32 r2_3  moderate    237 |    15.10             15.50  -0.40 |    15.21        16.90   1.3 | +0.067  0.050  +0.017 +0.003 | 16:46 17:60 18:68 19:74 20:80 21:84
qam64 r2_3  good        220 |    17.27             17.40  -0.13 |    17.41        18.56   1.9 | +0.083  0.030  +0.053 -0.004 | 17:67 18:70 19:78 20:86 21:90 22:94
qam64 r2_3  moderate    192 |    17.18             17.40  -0.22 |    17.28        18.57   1.7 | +0.074  0.030  +0.044 -0.001 | 17:49 18:64 19:70 20:74 21:80 22:82
qam64 r3_4  good        258 |    18.11             17.95  +0.16 |    18.17        19.54   1.6 | +0.063  0.030  +0.033 -0.002 | 19:62 20:67 21:73 22:82 23:85 24:89
qam64 r3_4  moderate    159 |    17.97             17.95  +0.02 |    17.92        19.76   1.2 | +0.058  0.030  +0.028 +0.007 | 19:54 20:62 21:68 22:70 23:74 24:77
```

The catalog gaps are one joint fit over AWGN, Good, Moderate and the IF filter (the
`evm_rate_selector.hpp` note); this is the fading half alone, so the expected offset is the note's
"+0.02-0.05 bit". Measured: -0.004 to +0.053. 8PSK R2/3 and QPSK R3/4 on Good match the
joint value; 16QAM R2/3 (+0.041/+0.046) and 64QAM R2/3 (+0.053/+0.044) sit at the top.

Caveat, acquisition: a group whose descriptor is never acquired writes no G lines, so these fits are
conditional on the group being demodulated - the selector's own domain (it only sees frames it
demodulated). 20-56 % of the groups sent per cell were not acquired; overall frame success including
them was 31-79 % per rung and channel, so the bands do bracket the waterfall.

QPSK R1/4 on Good decodes 80-100 % of its acquired groups at every dial point down to -3 dB, so its
eta / gap fit rests on few failures (the waterfall there is acquisition-limited, not decode-limited);
the Moderate fit (25 % at -2 dB) is the firmer of the two.

## Reproduce

- 1: `LOW_ONLY="16FSK  R1/4" LOW_SNRS=-16,...,0 lowsnr_floor --channel awgn|good|moderate --trials 20 --seed-base 0|1000|2000` (and `LOW_ONLY=16FSK-F`).
- 2a: `fading_index_sweep --waveform wide --channel C --snr S --seeds 5 --seed0 1 --frames 24`, S in -6, -3, 0, 3, 5, 10, 15, 20.
- 2b: `LOW_SNRS=-6,-3,0,5,10,20 lowsnr_floor --connect --channel C --trials 40 --seed-base 1..5`, with the tool patch (the seed base added to the channel seed, `FIDX,frame,snr,trial,index` to stderr per decoded CONNECT; 3 lines, not committed).
- 3: `measure_ack_fer --snr S --config burst_chunk --seed K --n 12 --channel C --mod M --rate R --geometry production --cfo-hz 7.3 --frame-log F`.

Raw data (Windows box, scratchpad `keep/`): `lowsnr/` (54 files), `fidx/` (24 CSVs), `cidx/` (15 runs, per-CONNECT readings), `evmmi/` (670 frame logs); fit scripts `lowsnr_fit.py`, `evmmi_run.py`, `evmmi_fit.py`.

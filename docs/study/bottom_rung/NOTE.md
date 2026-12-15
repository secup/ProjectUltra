# Bottom rung study: is there a better waveform than 16-FSK?

2026-12-15. Study only: nothing on main or v2. Code on the study branch `v2-study-bottom-rung`
(pushed to origin under the routing change, not a PR), worktree
`/private/tmp/claude-501/s/488266936879/scratchpad/wt-bottom-study`, `tools/bottom_study/`
(commits e6fac1eb, b5acb0da, 37d44e91, be057482; §11). Raw outputs:
`/private/tmp/claude-501/s/488266936879/scratchpad/bottom_study/` (`final/`, `final_ref/`,
`capacity.txt`, `code_floor_exact.txt`, `theory_fading_*.txt`, `drift_*.txt`).

Labels: **[M]** measured by simulation in this study, **[C]** computed (closed form or Monte Carlo
of a formula), **[A]** assumed, **[D]** quoted from v2's design docs (measured there, not re-run
here).

## Answer

- **Yes, and the better waveform is coherent.** A constant-envelope band-spread BPSK (MSK-DSSS:
  2000 chip/s half-sine chips, 8 a coded bit, 1/8 pilots, RAKE, decision-directed estimation)
  decodes the 16-FSK frame's 480 bits at **-15.93 / -15.65 dB on AWGN** (genie / real sync)
  against 16-FSK's -12.24 / -12.28: **+3.7 / +3.4 dB**; on ITU Good / Moderate / Poor +2.9 /
  +3.1 / +3.1 dB with genie sync [M, 200 frames, seeds 52201-52400]; +2.2 dB at 93.75 bps on
  AWGN. Every FER here is recovery under a perfect judge (the sent bytes), and "real" sync is the
  chirp detector's reading associated with the frame by truth (§1).
- **Noncoherent M-ary is not it.** 64-ary gains 0.25-0.5 dB at the code floor (the coordinator's
  0.16 / 0.47 dB claim holds), 64-FSK +0.5-0.7 dB in the chain; chirp keying gains on AWGN only
  at high code rates (M = 256: +1.9 dB) and loses on fading (Good -1.4 dB).
- **The coordinator's reference-phase arm, as specified**: +3.6 / +3.5 dB on AWGN (as good as
  MSK-DSSS, lowest PAPR), +2.3 dB on Good at 10 % but nothing at 1 % (no frequency diversity),
  and **-0.55 dB on Poor** (3.2 dB from a true-data oracle there, §5; how much of that is the
  1/4-energy reference's tracking rests on smoke points until the pending rows run). Spread
  at 1500 chip/s it loses 1.4 dB to the 300-2700 Hz band, has no RAKE, and collapses at 100 ppm.
- **The session floor will not follow the data frame by itself.** The chirp's misses cap every
  candidate on fading near -11 dB (MSK-DSSS real-sync gain there: +2.0 dB on Good, +1.11 on Poor;
  on Moderate its crossing lies above -11 dB, the grid's end, so ~+1.3 is an extrapolation), and the
  tone ACK fails 5 % at -12 dB AWGN. A coherent spread rung must also track sound-card drift (2.8
  dB lost at 100 ppm without; nothing with this study's pilot drift search).
- **Do now, receiver only**: BICM-ID on 16-FSK (+0.8 dB AWGN, +0.7-1.1 dB fading, no wire change).
  Then time-diverse sync and a better ACK; then MSK-DSSS as the bottom data rung (§10).


## 1. Setup

- **Scale [D]**: channel SNR = transmitter PEP over the noise in 3 kHz (sim.md). A constant
  envelope at the PEP has Eb/N0 = SNR + 10 log10(3000 / Rb): +18.06 dB at 46.875 bps, +15.05 dB at
  93.75 bps.
- **Frame [D]**: the 16-FSK DATA frame's block, 480 information bits (60 bytes incl. header and
  CRC), v2's turbo code (`fec::Codec`, max-log-MAP), R1/4 = 1920 air bits in 10.24 s (46.9 bps)
  and R1/2 = 960 bits in 5.12 s (93.75 bps). Every candidate carries the same 480 bits with the
  same code family in (nearly) the same airtime; a candidate whose symbol grid does not fit 1920
  bits uses the nearest valid air size and says so (the rate is shown in each row).
- **Same PEP [M]**: every candidate goes through tx's robust peak control (band 300-2700 Hz, clip
  at 1.0 x RMS, 4 passes, scaled to the peak 0.5) after the dual chirp. What a candidate loses to
  it is its measured envelope PAPR after control: 16-FSK 0.82 dB, 64-FSK 0.54, chirp keying
  0.70-0.86, MSK-DSSS 0.77, reference-phase unspread 0.25, reference-phase 750 chip/s 0.48,
  1500 chip/s 1.30. That body PAPR is the body's mean power under its peak, and only that: it is
  neither in-band distortion nor emissions. Each quantity on its own (`bottom_study ... --energy`,
  `energy.cpp`, one frame on seed 52201; keyed = peak control's 1024-sample lead, the body, its
  tail; energy in seconds at the peak power; occupied = 99 % of the keyed output's power; the
  envelope's largest value is at the target peak within 0.002 dB for every arm) [M]:

  | Arm | Body s | Keyed s | Body PAPR dB | Body energy (peak-s) | Keyed energy (peak-s) | Occupied 99 % (Hz) | Outside 300-2700 Hz |
  | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: |
  | 16-FSK R1/4 | 10.240 | 10.283 | 0.82 | 8.480 | 8.480 | 445-2602 | -44.9 dB |
  | 16-FSK R1/2 | 5.120 | 5.163 | 0.81 | 4.248 | 4.248 | 445-2602 | -45.5 dB |
  | 64-FSK | 10.240 | 10.283 | 0.57 | 8.986 | 8.986 | 504-2496 | -55.6 dB |
  | chirp-64 / -128 / -256 | 10.240 | 10.283 | 0.90 / 0.76 / 0.71 | 8.328 / 8.594 / 8.689 | the same | 469-2531 / 480-2520 / 492-2508 | -43.9 / -46.5 / -49.9 dB |
  | chirp-64, 5.12 s | 5.120 | 5.163 | 0.88 | 4.178 | 4.178 | 469-2531 | -44.4 dB |
  | MSK-DSSS 10.24 / 5.12 s | 10.241 / 5.121 | 10.283 / 5.163 | 0.77 / 0.76 | 8.575 / 4.296 | the same | 410-2566 | -40.8 / -40.0 dB |
  | ref-phase unspread R1/4 / R1/2 | 10.240 / 5.120 | 10.283 / 5.163 | 0.25 | 9.897 / 4.948 | the same | 984-2016 | -63.6 dB |
  | ref-phase 750 / 1500 chip/s | 10.240 | 10.283 | 0.46 / 1.31 | 9.216 / 7.577 | the same | 586-2426 / 422-2578 | -45.5 / -39.5 dB |

  The lead and tail carry under 1e-4 peak-seconds: the keyed energy is the body's. What a
  candidate gains or loses at equal peak is its body energy (the SNR scale is PEP over the noise);
  what it costs its neighbours is its occupied band and out-of-band power, which this table gives
  apart. None of the arms was measured for in-band distortion (EVM against the unclipped signal):
  not claimed.
- **Chain [D]**: tx analytic filter, `sim::Path` (gain from the SNR, ITU preset, 7.3 Hz dial),
  `sim::Receiver` noise, rx analytic filter. ITU presets as in sim.md: Good 0.5 ms / 0.1 Hz,
  Moderate 1 ms / 0.5 Hz, Poor 2 ms / 1 Hz, two equal Watterson paths.
- **Sync**: *genie* = true frame start and CFO; *real* = `sync::ChirpDetector` on the chirp in
  front of the frame (its start and CFO, the frame placed at the nominal distance), and each
  candidate's own residual search on top. A missed chirp counts as a failed frame and is also
  reported on its own. **The association is truth-assisted** (`common.cpp` `transmit`): of the
  detector's detections the one nearest the true chirp start within +-2400 samples is taken, with
  no check of the sweep order and no competition from other detections; a detection further away
  counts as a miss. So every "real" column below is *real (truth-associated)* sync: the detector's
  own start and CFO, but a receiver that must pick its chirp among false ones could do worse.
- **The decoder's judge is ideal** (`common.cpp` `decodeOnce`, lines 145-171): the turbo decoder
  stops on an iteration whose decisions equal the sent bytes. Every FER here is recovery under a
  perfect judge: not the wire's CRC acceptance, and no false delivery is measured or possible.
  The CRC's own false-accept cost (it grows with every extra decode a receiver tries: BICM-ID or
  decision-directed passes, several timings) is a separate number; for the ACK it is measured in
  `ACK.md`.
- **Statistics [M]**: 200 frames a point, seeds 52201-52400 (frame f on seed 52201 + f: content,
  noise and fading), FER with 95 % Wilson interval. `--frame-log FILE` writes one row per frame,
  missed chirps included, with the failure reason (ok / chirp_miss / decode_fail), so arms pair
  by seed; the runs of this note predate it. The tables give the SNR at FER 10 % (and 1 %
  where measured), log-FER interpolated between the two bracketing points; a 0.5-1 dB grid, so
  read a crossing to about +-0.15 dB on AWGN and +-0.3 dB on fading (one 200-frame point at
  10 % has a Wilson interval of 6.6-15 %).
- **Baseline check [M]**: this harness's 16-FSK (the production `phy::fsk16Modulate` and
  `Fsk16Demodulator`) against `tools/robust_fer` (the other agent's tool, worktree
  wt-robust-fer at 25d4f696, seeds 52001-52200, the station's full receive path):

  | FER 10 % at | robust_fer [D] | this harness, real sync [M] |
  | --- | ---: | ---: |
  | 16-FSK R1/4 AWGN | -12.31 | -12.28 |
  | 16-FSK R1/4 Good | -8.17 | -7.88 |
  | 16-FSK R1/2 AWGN | -10.41 | -10.36 |

  Within 0.05 dB on AWGN and 0.3 dB on Good (different seeds, and robust_fer's radios add ALC/PA),
  so the comparisons below are against the real baseline.

## 2. Candidates

All at the frame's 480 bits, the same turbo family, the same PEP, centred near 1500 Hz.

| Candidate | Symbol | Frame (47 bps) | Air bits / rate | Receiver |
| --- | --- | --- | --- | --- |
| **16-FSK** (control) | 16 tones 140.6 Hz apart, 21.3 ms | 480 symbols, 10.24 s | 1920, R1/4 | production `Fsk16Demodulator`, BICM |
| 16-FSK BICM-ID | same air | same | same | the same metrics, 4 demapper-decoder passes (extrinsic x 0.7) |
| 64-FSK (physics control) | 64 tones 31.25 Hz apart, 32 ms | 320 symbols | 1920, R1/4 | noncoherent, Rician metric, noise from median bin |
| M-ary chirp keying, M = 64 / 128 / 256 | cyclic shift of a 2 kHz up-sweep, 32 / 64 / 128 ms | 320 / 160 / 80 symbols, pilots 1/16, 1/20, 1/16 | 1800 R0.27 / 1064 R0.45 / 600 R0.80 | dechirp + correlation, pilot-measured delay profile (bin taps -8..+5), per-hypothesis Rician metric summed over taps (noncoherent RAKE), optional BICM-ID |
| **MSK-DSSS** (coherent band-spread) | offset-QPSK half-sine chips (constant envelope) 2000 chip/s, 8 chips per coded bit (4 ms) | 2560 slots, 1 in 8 a known pilot | 2240, R0.214 | pilot delay profile + matching-pursuit fingers (up to 3), joint LS finger gains, Gaussian kernel smoother with leave-one-out-CV width, MRC, 3 passes of decision-directed re-estimation from the decoder's soft output; real sync adds a CFO search +-8 Hz (0.25 Hz, then 5 mHz on all pilots) |
| **Reference-phase** (the coordinator's arm, as specified) | one coded bit per 256 samples (5.33 ms): c(t)[cos th + j d sin th], 3/4 energy antipodal, 1/4 known reference | 1920 bits | 1920, R1/4 | as written (§5): de-rotate, subtract reference, integrate quadrature against sin th; c(t) = 1 / 750 / 1500 chip/s |

At 93.75 bps: 16-FSK R1/2 (960 bits, 5.12 s), chirp-64 in 5.12 s (152 data symbols, 912 bits,
R0.53), MSK-DSSS in 5.12 s (1120 data slots, R0.43), reference-phase R1/2 (960 bits, 5.12 s).

Rejected without simulation (physics, not taste): any linear multi-carrier or QAM-like set (PAPR
6-10 dB on a peak-limited radio; v1's 8-carrier DBPSK rode ~5.4 dB under the channel [D]);
differential detection of a spread or unspread BPSK stream (two-symbol differential BPSK at
R1/4 needs Eb/N0 4.08 dB, 4.85 dB more than coherent BPSK and no better than 16-FSK's 4.15 [C],
because at the floor each symbol's own SNR is about -5 dB and the phase reference is as noisy as
the data); coherent biorthogonal sets (Walsh +-) share BPSK-DSSS's channel-estimation problem and
its Shannon limit at these low spectral efficiencies [A, not simulated], so DSSS stands for them.

## 3. Theory first (AWGN), and the code each candidate actually has

Columns, all channel SNR at FER 10 % (or the limit), 46.9 bps unless marked:
- **Limit [C]**: the constellation-constrained Shannon limit at the candidate's code rate
  (noncoherent orthogonal M-ary: CM = joint symbol, BICM = bitwise, Monte Carlo with the exact
  ln I0 law, `capacity.py`); coherent: BPSK capacity, plus the energy the candidate spends on
  reference/pilots, plus its measured PAPR.
- **Code floor [M]**: v2's turbo decoder on ideal symbol metrics (`code_floor`: exact AWGN, known
  SNR, no channel, no sync), 200 frames a point, the same seeds; then the candidate's pilots and
  PAPR added [C]. This is "the receiver is perfect".
- **Sim genie / real [M]**: the full chain of §1.

| Candidate | Limit, CM / BICM [C] | Code floor + overhead + PAPR | Sim genie [M] | Sim real sync [M] |
| --- | ---: | ---: | ---: | ---: |
| 16-FSK R1/4 | -14.64 / -13.10 | -12.18 | **-12.24** | **-12.28** |
| 16-FSK R1/4, BICM-ID receiver | -14.64 (CM) | | -13.03 | -13.05 |
| 64-FSK R1/4 | -15.85 / -13.50 | -12.71 | -12.75 | -12.78 |
| chirp-64 R0.27 | ~-15.3 / -12.9 | -12.35 | -12.30 | -12.27 |
| chirp-64 R0.27, BICM-ID | | | -12.98 | -12.97 |
| chirp-128 R0.45 | ~-16.2 / -14.2 | -13.62 | -13.56 | -13.55 |
| chirp-256 R0.80 | ~-16.3 / -14.9 | -14.05 | -14.13 | -14.11 |
| MSK-DSSS R0.21, pilots 1/8 | -17.60 | -15.91 | **-15.93** | **-15.65** |
| reference-phase unspread R1/4 | -17.33 | -15.77 | **-15.83** | **-15.78** |
| reference-phase 1500 chip/s R1/4 | -16.28 | -14.72 | -14.44 | -14.5: 19.5 % (b) |
| reference-phase 750 chip/s R1/4 | -17.10 | -15.54 | ~-15.7 (s) | not run |
| *93.75 bps* | | | | |
| 16-FSK R1/2 | -12.19 / -10.96 | -10.29 | **-10.35** | **-10.36** |
| 16-FSK R1/2, BICM-ID | -12.19 (CM) | | -10.73 | |
| chirp-64 R0.53 | / ~-11.2 | -10.62 | -10.53 | -10.55 |
| MSK-DSSS R0.43 | -13.83 | -12.66 | **-12.59** | **-12.62** |
| reference-phase unspread R1/2 | -13.36 | -12.24 | ~-12.2 (s) | not run |

(Limits with "~" scale capacity.txt's no-pilot rate by the pilot share; the chirp limits use
capacity.txt's 2 kHz grid at R1/4, R0.43 and R0.75 plus the pilot share and PAPR.)

What this says, before any fading:
- **Every receiver sits on its code floor** (genie within 0.1 dB of "code floor + overhead +
  PAPR", except the 1500 chip/s reference-phase arm, which beats its own prediction by 0.3 dB: the
  interpolation error plus, probably, a share of its 1.30 dB PAPR that is out-of-band energy the
  correlator never counted [not resolved]). So on AWGN the differences between candidates
  are modulation (CM vs BICM, coherent vs not), overhead and PAPR, not receiver quality.
- **The code gap is common**: v2's turbo code at k = 480 sits 0.9-1.7 dB above each
  constellation's limit (BPSK R1/4: Eb/N0 0.79 dB [M] against -0.77..-0.87 [C, two Monte Carlo
  runs], 1.6-1.7 dB; 16-ary R1/4: 5.06 against 4.15 BICM, 0.9 dB [M/C]). A better code moves every candidate; it does not change the
  ranking.
- **Noncoherent M-ary at a fixed 2 kHz band**: going from 16 to 64 tones at the same R1/4 buys
  0.25 dB at the code floor [M] (BICM capacity 0.12 dB [C]), and 0.5 dB at R1/2 [M] (BICM 0.49
  [C]). The coordinator's paper claim (about 0.16 / 0.47 dB) is **confirmed**. Larger M only pays
  when the band and rate let the code rate rise with it (chirp-256 at R0.80: +1.9 dB on AWGN),
  which is exactly what fading punishes (§4).
- **Coherent BPSK is the only family with ~3.5 dB on the table**: BPSK at R1/4 needs Eb/N0
  0.79 dB [M] where 16-FSK needs 5.06 [M]: 4.27 dB, of which the reference (1/4: 1.25 dB) or the
  pilots (1/8: 0.58 dB) and the PAPR give back part.
- **The paper numbers for the reference-phase arm** reproduce as asymptotics: BPSK capacity +
  1.25 dB reference = -17.58 dB at 46.9 bps [C] (paper -17.61) and -13.62 at 93.75 (paper
  -13.62); 16-FSK BICM -13.92 / -11.76 [C] (paper -13.88 / -11.78). The finite-block screen
  (-17.18) assumes a code 1.35 dB better than v2's turbo code; with v2's code the arm measures
  -15.83 (genie), the same 3.6 dB ahead of 16-FSK the paper predicts in relative terms.


## 4. Results: required SNR per candidate x channel x rate

Channel SNR (dB) at **FER 10 %**. *Theory* on AWGN = "code floor + overhead + PAPR" of §3 [C/M];
on fading = an ideal-CSI MI-outage prediction [C] (`fading_theory.py`: a replica of sim's
two-path Gaussian-Doppler channel, each symbol's instantaneous SNR through the candidate's AWGN
BICM mutual-information curve, the frame lost when its mean MI is under the value at which the
same code hits FER 10 % on AWGN; 1000 channel draws a point). *Genie / real* [M]: 200 frames a
point, seeds 52201-52400; "real" includes the missed chirps (§8). Bold = the baseline and the
two coherent candidates. "real" is truth-associated chirp sync (§1). "s" = smoke point (40-100 frames, seeds from 52201), not a 200-frame curve; the full curves are §11's Windows list. ">" = the crossing lies past the grid's last point (not bracketed).

**46.9 bps**

| Candidate | AWGN theory | AWGN genie | AWGN real | Good theory | Good genie | Good real | Mod. theory | Mod. genie | Mod. real | Poor theory | Poor genie | Poor real |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **16-FSK** | -12.18 | **-12.24** | **-12.28** | -9.3 | **-8.16** | **-7.88** | -10.4 | **-10.16** | **-9.58** | -10.8 | **-10.42** | **-10.14** |
| 16-FSK BICM-ID | | -13.03 | -13.05 | | -8.92 | -8.60 | | ~-11.2 (s) | | | ~-11.3 (s) | |
| 64-FSK | -12.71 | -12.75 | -12.78 | -9.5 | -8.85 | -8.52 | -10.8 | -10.81 | | -11.1 | -11.13 | |
| chirp-64 | -12.35 | -12.30 | -12.27 | -9.4 (RAKE bound) | -7.83 | -7.42 | | | | | | |
| chirp-64 BICM-ID | | -12.98 | -12.97 | | -8.60 | -8.07 | | | | | | |
| chirp-128 | -13.62 | -13.56 | -13.55 | | -8.69 | -8.09 | | -10.05 | | | -10.57 | |
| chirp-256 | -14.05 | -14.13 | -14.11 | | -6.79 | > -5 (11 % at -5) | | | | | | |
| **MSK-DSSS** | -15.91 | **-15.93** | **-15.65** | -12.6 | **-11.09** | **-9.86** | -14.2 | **-13.27** | **> -11** (a) | -14.6 | **-13.48** | **-11.25** |
| **ref-phase unspread** (as written) | -15.77 | **-15.83** | **-15.78** | -10.6 | **-10.44** | **-9.35** | -13.1 | **~-12.1 (s)** | | -13.6 | **-9.87** | |
| ref-phase unspread, genie CSI | | ~-16.0 (s, 40 frames) | | | ~-10.4 (s) | | | ~-12.6 (s) | | | -13.07 | |
| ref-phase 750 chip/s | -15.54 | ~-15.7 (s) | | | ~-9.8 (s) | | | | | | | |
| ref-phase 1500 chip/s | -14.72 | -14.44 | -14.5: 19.5 % (b) | | -8.74 | | | ~-9.5 (s) | | | ~-9.7 (s) | |

(a) the grid ends at -11 dB with FER 11 % (22 of 200), every failure a missed chirp: the crossing
is above -11 dB and not bracketed; ~-10.9 is an extrapolation. The decodable frames alone reach 10 %
at the genie point. (b) the run was stopped at the routing change before its last two points.

**93.75 bps**

| Candidate | AWGN theory | AWGN genie | AWGN real | Good theory | Good genie | Good real | Mod. theory | Poor theory |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **16-FSK R1/2** | -10.29 | **-10.35** | **-10.36** | -5.4 | **-4.00** | **-4.00** | -6.2 | -6.7 |
| 16-FSK R1/2 BICM-ID | | -10.73 | | | -4.35 | | | |
| chirp-64 R0.53 | -10.62 | -10.53 | -10.55 | -7.0 (RAKE bound) | -4.13 | > -4 | -7.4 | -8.1 |
| **MSK-DSSS R0.43** | -12.66 | **-12.59** | **-12.62** | -8.7 | **> -7** (c) | (c) | -10.1 | -10.6 |
| ref-phase unspread R1/2 | -12.24 | ~-12.2 (s) | | -4.9 | > -4 (s: 16 % at -4) | | -7.3 | -8.1 |

(c) genie: 11 % at -7 dB, the grid's last point, so the crossing is above -7 dB (~-6.8 is a
projection); the real-sync run has only its -13 dB point. Moderate / Poor at 93.75 bps were not run
(routed to the Windows sweep, §11); the MI theory is there.

**Gains over 16-FSK at FER 10 % (dB)**

| | AWGN genie / real | Good genie / real | Moderate genie / real | Poor genie / real | 93.75 bps AWGN / Good genie |
| --- | --- | --- | --- | --- | --- |
| 16-FSK BICM-ID (receiver only) | +0.79 / +0.77 | +0.76 / +0.72 | ~+1.1 (s) / - | ~+0.9 (s) / - | +0.38 / +0.35 |
| 64-FSK | +0.51 / +0.50 | +0.69 / +0.64 | +0.65 / - | +0.71 / - | |
| chirp-128 | +1.32 / +1.27 | +0.53 / +0.21 | -0.11 / - | +0.15 / - | |
| chirp-256 | +1.89 / +1.83 | -1.37 / < -2.9 (real > -5) | | | |
| **MSK-DSSS** | **+3.69 / +3.37** | **+2.93 / +1.98** | **+3.11 / < +1.4** (crossing above -11, ~+1.3 extrapolated) | **+3.06 / +1.11** (bracketed, 1.108) | **+2.23** (bracketed) **/ ~+2.8** (a projection: genie crossing above -7) |
| **ref-phase unspread** (as written) | **+3.59 / +3.50** | **+2.28 / +1.47** | ~+1.9 (s) / - | **-0.55** / - | ~+1.85 (s) / < 0 (s) |
| ref-phase 1500 chip/s | +2.20 / - | +0.58 / - | | | |

Reading the fading theory against the genie measurements: the ideal-CSI MI-outage prediction
is 0.7-1.1 dB optimistic on Good for 16-FSK and 64-FSK (a 0.1 Hz fade lasts most of a frame and
the demodulator reads amplitude and noise from that same frame) and within 0.4 dB on Moderate and
Poor; 0.9-1.5 dB optimistic for MSK-DSSS (its pilot channel estimate, the price of coherence);
within 0.2 dB for the unspread reference arm on Good and **3.7 dB optimistic for it on Poor**:
the tracking loss of §5.

## 5. The reference-phase arm (the coordinator's design), measured as specified

**Built as written** (`tools/bottom_study/ref_wave.cpp`, not tuned before measuring): T = 256
samples per coded bit, s(t) = c(t)[cos th(u) + j d sin th(u)], w(v) = (1 - cos(pi clamp(v,0,1)))/2,
th(u) = (pi/2) w(4 min(u, 1-u)), unit envelope, centred at 1500 Hz. c(t) = 1, or a frame-long
phase sequence frozen once (`Random(0x5eed).child("ref-phase-sequence")`) at 750 or 1500 chip/s
(64 / 32 samples a chip), increments 0, +-pi/2, +-pi with probabilities 1/4, 1/4, 1/4, 1/8, 1/8,
each ramped by w across its chip. Receiver as written: de-rotate by c(t) and the channel, subtract
the known reference projection, integrate the quadrature against sin th, LLR = 4 Im{h* x} / (sigma^2
+ var(h) sum sin^2). What the text left open, and what was chosen: the channel estimate is each
bit's reference projection (sum z cos th / sum cos^2) smoothed by a Gaussian kernel whose width is
picked by leave-one-out cross-validation; one correlator at the delay with the most
block-coherent reference energy (-1..+3.5 ms); with real sync, the residual CFO searched on the
reference (+-8 Hz, then 5 mHz).

**Checks of the design itself [C]**: the energy split is exact (sum sin^2 / T = 0.750, sum cos^2
/ T = 0.250). But the reference and the data are **not orthogonal**: both cos th and sin th are
>= 0, sum sin th cos th / T = 0.118, so the reference projection carries j d (0.118 / 0.25) =
0.47 j d of the channel. Zero-mean over random data, so a kernel over tens of bits averages it
(at -16 dB it is ~16 dB under the thermal noise of one bit's projection); a data-free reference
would be cos th - 0.157 sin th, which keeps 0.231 T of energy (-0.34 dB). It mattered once
here: a "genie CSI" built from the noiseless reference projection decoded nothing, and the bound
had to be built from the whole known symbol.

**Measured [M]** (200 frames unless "s"):
- **AWGN**: unspread -15.83 genie / -15.78 real, **3.6 / 3.5 dB better than 16-FSK**, on its code
  floor (-15.77); the paper's -17.18 assumes a code 1.35 dB better than v2's turbo code at k =
  480 (§3). Spread versions pay the 300-2700 Hz band: a pi step ramped over one 1500 chip/s chip
  sweeps the instantaneous frequency +-1180 Hz around 1500 Hz [C], so peak control clips it to
  PAPR 1.30 dB (unspread 0.25, 750 chip/s 0.48) and the 1500 chip/s arm needs -14.44 (+2.2 over
  16-FSK; perfect CSI on the same signal measured the same 1.3-1.4 dB behind unspread, 40 frames
  s). 750 chip/s: ~-15.7 (s: -16 dB 50 %, -15.5 dB 2 %), Good ~-9.8 (s); on Moderate and Poor the 1500 chip/s single correlator is worse than 16-FSK (~-9.5 / ~-9.7, s).
- **Good**: unspread -10.44 genie (+2.3), -9.35 real (+1.5); but it reaches 1 % only at -6 dB, no
  better than 16-FSK's -6.36: one flat Rayleigh-like fade at 1500 Hz, no frequency diversity.
  1500 chip/s: -8.74 (+0.6): the as-written single correlator collects one of Good's two paths
  (one chip apart), the other is interference.
- **Gap to a true-data oracle** (as written vs "perfect CSI" for the same correlator, genie sync;
  that CSI is built per bit from the noiseless signal and the *true* data, so the gap is to an
  oracle, not a pure tracking loss):

  | | as written | perfect CSI (true-data oracle) | gap | whole symbol known (data-aided bound) |
  | --- | ---: | ---: | ---: | ---: |
  | AWGN | -15.83 | ~-16.0 (s, 40 frames) | ~0.1 | |
  | Good (0.1 Hz) | -10.44 | ~-10.4 (s) | ~0 | ~-10.4 (s) |
  | Moderate (0.5 Hz) | ~-12.1 (200 + s) | ~-12.6 (s) | ~0.5 | |
  | Poor (1 Hz) | **-9.87** | **-13.07** | **3.20 dB** | ~-12.1 (s) |

  The paper named this its main risk, and it shows: as written, the arm on Poor is **0.55 dB
  worse than 16-FSK**. Splitting the 3.20 dB gap (to a true-data oracle): the data-aided bound uses the same smoother and
  suffers the same intersymbol interference (Poor's second path is 96 samples late, 37 % of a
  bit, and the specified single correlator has no equaliser), differing only in 4x the
  estimation energy, and on a smoke point it recovers ~2.2 dB; so up to 2.2-3.2 dB may be
  estimation (the rest may be ISI, which the perfect-CSI bound absorbs because it is built per bit
  from the noiseless signal). The ~2.2 dB rests on that smoke point until the pending rows
  (`ref0wknown`, `ref0wcsi`, full_curves.sh) run.
- **The reviewer's oblique (data-null) reference projection** is now an option
  (`--ref-proj oblique`, ref_wave.cpp): it reads h for either data bit (the plain projection reads
  h (1 + 0.472 j d)) at a noise penalty of 10 log10(C / (C - X^2 / S)) = 0.33512 dB on the channel
  observation only, the smoother's variance taking the same denominator
  (`bottom_study --wave ref --self-test`: noise-free |h_obs - h| / |h| < 1e-6 for d = +-1, unspread
  and 1500 chip/s; 400,000 noise bits give 0.338 dB; the data statistic's noise unchanged and
  uncorrelated with the observation's). Not measured on seeds 52201-52400: that comparison needs
  its own agreement.
  Per bit, the reference projection is at about -7 dB SNR at -13 dB [C], against a coherence time
  of ~0.3 s (~60 bits) on Poor. Part of the loss may be this study's choice of smoother (the CV
  kernel width); the specification does not fix one [open]. MSK-DSSS's decision-directed passes
  are the real-receiver form of the data-aided bound: Poor -13.48.
- **Real sync**: the chirp's misses as for every candidate (§8); AWGN real costs 0.05 dB.
- **Drift**: unspread ~0.3 dB at 100 ppm (s); 1500 chip/s at 100 ppm: > 2.5 dB lost (s: 40 % at -12 dB where 0 ppm needs -14.44 for 10 %): the specification has no drift tracking, and 49 samples of drift is 1.5 of its 32-sample chips.

**Verdict on the arm**: on AWGN it is as good as MSK-DSSS (within 0.1 dB) with the simplest
transmitter and the lowest PAPR, because both are coherent BPSK on the same code. On fading it
loses to MSK-DSSS everywhere: no frequency diversity unspread, no RAKE spread, and its
reference-only channel estimate (as built here) sits 3.2 dB from a true-data oracle on Poor. Its useful idea is the continuous reference (no pilot slots, trivial
timing); its missing pieces are exactly MSK-DSSS's receiver (multipath combining and
decision-directed estimation), at which point it is a spread coherent BPSK with 1/4 reference
energy instead of 1/8 pilots.


## 6. Where the dB go (47 bps, AWGN, against coherent BPSK's limit -18.93 dB [C])

| Loss | 16-FSK | MSK-DSSS | reference-phase unspread | chirp-256 |
| --- | ---: | ---: | ---: | ---: |
| noncoherent orthogonal vs coherent (CM) [C] | 3.47 | - | - | 1.65 |
| bitwise (BICM) vs joint demapping [C] | 1.54 | - | - | 1.40 |
| reference / pilot energy [C] | - | 0.58 (1/8) | 1.25 (1/4) | 0.28 (1/16) |
| code gap, v2 turbo at k = 480 [M vs C] | 0.92 | 1.69 | 1.66 | 0.84 |
| PAPR after peak control [M] | 0.82 | 0.77 | 0.25 | 0.70 |
| remainder: receiver vs ideal metrics (genie) [M] | -0.06 | -0.02 | -0.06 | -0.07 |
| = FER 10 %, genie [M] | -12.24 | -15.93 | -15.83 | -14.13 |
| real sync minus genie (chirp CFO/timing residual) [M] | -0.04 | +0.28 | +0.05 | +0.02 |

(The rows add up to the measured point within the interpolation error; "code gap" is measured
code floor minus the constellation's capacity at the same rate, BICM capacity for the noncoherent
sets.) On fading the order changes: what matters there is diversity (frequency from resolved paths,
time from the frame's 10 s against the Doppler) and estimation (§4, §5):
- **Frequency diversity**: on Good the two paths are 0.5 ms apart, one 2000 chip/s chip;
  MSK-DSSS's two fingers see them partly resolved (pulse correlation 0.32 at one chip [C]), the
  unspread reference-phase signal at 1500 Hz sees a single flat Rayleigh-like fade. That is why
  the unspread arm reaches 1 % on Good only at -6 dB [M], no better than 16-FSK (-6.36 [M]), while
  its 10 % point is 2.3 dB better.
- **Time diversity**: a 10.24 s frame against 0.1 Hz Doppler (Good) is one to two independent
  fades; at 93.75 bps (5.12 s) less, which is why every R1/2 curve on Good has a long tail (16-FSK
  R1/2 Good: 10 % at -4.0, 6.5 % still at -3 dB [M]).
- **Estimation**: §5's measured tracking loss.
- **Sync outage**: the chirp, §8.


## 7. Sound-card clock drift: the hazard a coherent long frame adds

No shared timebase: a receiving card 100 ppm off stretches a 10.24 s frame by 49 samples (two
2000 chip/s chips) [C]. A rung-1 call never learns the ratio today (robust_fer [D]: bursts of one
member). Measured with the sim's own card resampler (`sim::kCardResampler`) on the receiving side,
real sync, AWGN (100 frames a point unless marked; seeds from 52201):

| | 0 ppm | +100 ppm | -150 ppm |
| --- | --- | --- | --- |
| 16-FSK | -12.5: 45 %, -12: 1.5 % (200) | -12.5: 69 %, -12: 11 % (~0.3 dB) | |
| MSK-DSSS, no drift tracking | -16: 32.5 %, -15.5: 6 % (200) | -15.5: 94 %, -14: 44 %, -12: 2 % (50 frames; ~2.8 dB lost, worse than 16-FSK) | |
| MSK-DSSS + pilot drift search | -16: 34 %, -15.5: 5 %, -15: 1 % | -16: 37 %, -15.5: 4 %, -15: 1 % (nothing lost) | -16: 38 %, -15.5: 4 %, -15: 2 % (50 frames; nothing lost) |
| reference-phase unspread, as written | -16: 26 %, -15.5: 3 % (200) | -15.5: 12 %, -14: 0 (50 frames; ~0.3 dB) | |
| reference-phase 1500 chip/s, as written | -14.5: 19.5 % (200) | -14: 100 %, -12: 40 % (50 frames; > 2.5 dB lost) | |

The drift search (scratch, `--drift`): the pilots' 0.128 s block energies on a delay grid wide
enough for +-250 ppm (-128..+248 samples), each block shifted by rho t_b with linear
interpolation, rho on a 2 ppm grid jointly with the coarse CFO; then the baseband is resampled by
1 + rho and the normal receiver runs. Its estimate scatters by about 12 ppm rms at -15.5 dB
(12 frames each at 0 and -150 ppm, and at +100 ppm on an earlier, coarser grid [M]): 5.90 samples
rms at the frame's end (10.24 s), a scatter, not a bound; small against a 48-sample pulse. **A coherent spread rung must carry this; a narrowband or
FSK rung barely notices.** robust_fer's 16-FSK figure for 100 ppm is 0.17 dB on the 50 % point
[D].


## 8. Sync, ACK and connect: can they reach the new floor?

**The chirp [M]** (`sync::ChirpDetector` in front of every frame; the same seeds give the same
misses for every candidate, so one row serves all; 200 frames per cell):

| Missed chirps | -17 | -16 | -15 | -14 | -13 | -12 | -11 | -10 | -9 | -8 | -6 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| AWGN | 4.5 % | 0.5 % | 0 | 0 | | | | | | | |
| Good | | | | 23.5 % | 19.5 % | 13 % | 9.5 % | 8 % | 5 % | 4 % | 1.5 % |
| Moderate | | | 41 % | 31 % | 22.5 % | 16.5 % | 11 % | 6.5 % | 4 % | 3 % | |
| Poor | | | 41.5 % | 30 % | 19 % | 13.5 % | 7.5 % | 3.5 % | 1.5 % | 1 % | |

(Consistent with sync.md's detector table [D]: Good -12 dB 88-89 % found, Moderate -11 dB
91-92 %.) So:
- **AWGN: the chirp is not the limit** for a rung at -15.7 dB (0.5 % missed at -16 dB); it starts
  to bite at -16.5 (1.5 %) and its 50 % point is about -19 dB [D].
- **Fading: the chirp is already the limit.** Its misses alone reach 10 % at about -11.1 dB
  (Good), -10.8 (Moderate) and -11.5 (Poor) [M]. Every candidate whose frame decodes below that
  is capped there: MSK-DSSS's genie points on Moderate / Poor (-13.3 / -13.5) become above -11
  (not bracketed; ~-10.9 extrapolated) / -11.25 with real sync, and at -11 dB on Moderate every one of its 22 failures (of 200) was a
  missed chirp [M]. Even 16-FSK loses 0.3-0.6 dB to it on fading today.
- **What it would need**: a second, time-diverse way to find the frame. A 1.2 s chirp sits
  inside one fade (coherence time about 1 / (2 pi sigma_f) = 3.2 s on Good, 0.6 s on Moderate
  [C]); more chirp energy fights a Rayleigh-like tail at ~1 decade per 5-6 dB [M, the Good row]. Three
  options, cheapest first:
  1. **Expected-arrival search, no new air**: a receiver in session knows when the sender's next
     frame can start (its own ACK's end plus the sender's turnaround window), as the tone ACK
     already exploits ("the ACK needs no chirp" [D]). A coherent rung's pilots (1 in 8 slots:
     1.28 s of PEP energy per frame, more than the chirp's 1.0 s of sweep, spread over 10 s)
     can be correlated over that window at the session CFO. Its miss rate then follows the
     frame's own time diversity instead of one fade. Not simulated here [A]; the cost is a
     timing search of +-(window) at 2-sample steps over the pilots (rough count: a 1 s window =
     24,000 offsets x 320 pilots x 192 samples ~ 1.5 G MAC per frame, FFT-based ~0.1 s CPU [C]).
  2. **A second chirp after the frame** (+1.2 s per 10.24 s frame, -10 % throughput [C]); if the
     two misses were independent (10 s apart, 3x the Good coherence time [A]), Good -12 dB 13 % ->
     1.7 %, Moderate -12 dB 16.5 % -> 2.7 % [C].
  3. A longer chirp: doubles energy (+3 dB) for +1.2 s, but stays inside one Good fade [C].

**The tone ACK [D]** (phy.md, `ack_probe`, 400 ACKs a cell): AWGN 5 % at -12 dB, 37 % at -13,
84 % at -14; Good 30 % at -10, 15 % at -8, 7 % at -6. A data rung at -15.7 dB needs the ACK
about 3.5-4 dB better on AWGN; on Good the ACK already fails 15 % at 16-FSK's own -8 dB floor
(robust_fer's note says the same [D]).
- **Energy route**: the same 16-FSK ACK ~2.3x longer (1.54 -> ~3.5 s) buys +3.5 dB on AWGN [C,
  energy scaling, its sync scaled with it]. Half-duplex cost per frame cycle: with the chirp,
  the frame and ~1.5 s of turnarounds and guards [A], 14.5 -> 16.4 s, -12 % goodput [C].
- **Coherent route**: the ACK's 56-bit block coded to ~240 bits on the DSSS waveform (session
  CFO and timing known, ~1.1 s): the 3.5 dB the data frame gains, if its channel estimate holds
  over 1.1 s (on AWGN it does: the kernel width goes to the whole frame) [A, not simulated].
  Same air time as today's ACK.
- **Free**: BICM-ID on the ACK's 16-FSK decoder, ~+0.8 dB if the data-frame result transfers
  [A].
- On Good no route fixes the fade outage of a 1.5 s ACK inside one 0.1 Hz fade except time
  diversity (two halves ~3 s apart) or ARQ.

**Connect [A, by the same arithmetic]**: PING / CONNECT / CONNECT_ACK are 16-FSK (and fast
DBPSK) codewords. A session cannot open below their floor, so a lower data rung needs the
handshake on a waveform at least as good (the coherent rung itself, with the chirp as today; on
AWGN the chirp is good to -16 dB). Until then the new rung would only serve sessions that
opened higher and then faded down, which is exactly the waveform-follow case.


## 9. Implementation risk and CPU

CPU [M]: receiver time per 10.24 s frame, one thread, this Mac (shared with other jobs, so read
the ratios, not the absolutes), demodulation + estimation + decoding, the channel excluded;
`cpu.sh`. Per symbol = per coded bit for the binary candidates, per M-ary symbol otherwise.

| Receiver | ms / frame, decodes first pass (AWGN -11 / Good -4) | ms / frame at its AWGN floor | per symbol |
| --- | ---: | ---: | ---: |
| 16-FSK | 3.8 / 3.7 | 4.1 (-12.5) | 8 us (480 symbols) |
| 16-FSK BICM-ID | 4.4 / 4.4 | 6.3 (-13, 2.3 passes) | 13 us |
| 64-FSK | 25 / 25 | | 78 us (320) |
| chirp-128 / -256 | 45 / 85 (both channels) | 85 (-14, chirp-256) | 0.28 / 1.1 ms (brute force; an FFT receiver ~10x less [A]) |
| MSK-DSSS, genie sync | 13.5 / 20.8 | 13.8 (-16) | 5-8 us (2560 slots) |
| MSK-DSSS, real sync, CFO + drift search | 189 / 246 | 214 (-16, 1.6 passes) | 75-95 us (the search, unoptimised) |
| reference-phase unspread / 1500 chip/s | 104 / 102 (genie), 118 / 117 (real) | 105 (-16) | 55 us (1920 bits; the 109-delay search) |

None of these is a real-time problem (the frame lasts 10.24 s); the scratch receivers are
unoptimised (the reference-phase arm's delay search projects every bit at 109 delays; the chirp
receiver correlates by brute force, not FFT).

| Candidate | TX | RX | Risk |
| --- | --- | --- | --- |
| 16-FSK BICM-ID | none | the demapper takes the decoder's extrinsic, 4 passes | **low**: receiver only, no wire change; in production the CRC judges every pass (here a perfect judge did, §1: each extra pass adds CRC trials, whose false-accept cost is not measured here) |
| 64-FSK | new tone set | as 16-FSK | low; wire change for +0.5-0.7 dB |
| chirp keying | new | dechirp/FFT, pilot profile | low to build, but no fading gain: not worth a wire change |
| MSK-DSSS | trivial (OQPSK half-sine chips, a PN and a pilot grid) | the largest: profile + fingers, joint LS, CV smoother, DD passes, CFO search, **drift search** | **medium**: every part exists here and measured; the risks are drift (handled, §7), Poor's CFO phantom (+-8 Hz search covers v2's <= 5.8 Hz [D]), chirp timing spread on Poor (rms 30-47 samples [M]; the delay grid spans -48..+168), and DD self-confirmation (v1's failure [D]: here DD uses the decoder's soft posteriors only after a failed decode, and a perfect judge decides, §1; with the wire's CRC the passes add CRC trials) |
| reference-phase unspread | trivial | simplest coherent receiver | low to build; **its weakness is physical**: no frequency diversity (one flat fade at 1500 Hz) and a reference-only estimate 3.2 dB from a true-data oracle on 1 Hz Doppler here (§5) |
| reference-phase spread | trivial | needs a RAKE and drift tracking the specification does not have | medium; loses 1.4 dB to the 300-2700 Hz band at 1500 chip/s |


## 10. Recommendation and production slices

**Waveform answer: yes, a completely different waveform is better, and it is coherent.** A
constant-envelope band-spread BPSK (MSK-DSSS: 2000 chip/s half-sine offset-QPSK chips, 8 chips a
coded bit, 1 slot in 8 a pilot, RAKE fingers, a cross-validated kernel channel estimate,
decision-directed passes from the decoder's soft output, a pilot drift search) decodes the same
480-bit frame **3.7 dB (genie) / 3.4 dB (real sync) lower than 16-FSK on AWGN and ~3 dB lower on
ITU Good, Moderate and Poor** (genie sync), 2.2 dB at 93.75 bps on AWGN (bracketed; Good's ~2.8
is a projection past the grid's end); at 93.75 bps it needs less
SNR on AWGN (-12.6) than 16-FSK does at half the rate (-12.24). It costs ~0.6 dB of pilots, the
same PAPR as 16-FSK and tens of ms of CPU a frame. **Noncoherent M-ary is not the answer**: 64-ary
buys 0.25-0.5 dB at the code floor (the paper's 0.16 / 0.47 dB claim holds), 64-FSK +0.5-0.7 dB in
the full chain, and chirp keying gains on AWGN only by raising its code rate (M = 256, R0.80:
+1.9 dB), which fading punishes (Good -1.4 dB, real sync -2.8). **The reference-phase arm as
specified** equals MSK-DSSS on AWGN (+3.5 dB, lowest PAPR) but gains only +1.5-2.3 dB on Good,
nothing at 1 % FER there, and is 0.55 dB worse than 16-FSK on Poor (tracking, §5).

**But the session floor is not the data frame's.** With real (truth-associated) sync the chirp's misses cap every
candidate on fading near -11 dB (MSK-DSSS's real-sync gain shrinks to +2.0 Good, +1.11 Poor, and
on Moderate under +1.4: its crossing lies above -11 dB, ~+1.3 extrapolated), and the tone ACK fails 5 % at -12 dB on AWGN. A new rung alone would move the AWGN
session floor by ~0 dB (ACK-bound) and the fading floor by ~1-2 dB.

So, in order (each slice is measurable on its own, smallest first):
1. **16-FSK BICM-ID, receiver only, no wire change** (now): rx feeds the turbo decoder's
   extrinsic back to the 16-FSK demapper, up to 4 passes, the CRC judging each (measured here
   under a perfect judge, §1; the passes' CRC false-accept cost is to measure in the gate). Measured on the
   data frame: +0.79 dB AWGN, +0.76 Good (genie), +0.72 Good real, +0.38 at R1/2 [M]. Apply the
   same to the tone ACK and the 16-FSK CONNECT (ACK effect not measured [A]). Gate: robust_fer
   rung 1/2 rows and ack_probe, 200 frames, seeds of the doc.
2. **Sync with time diversity** (design + measure, no new waveform): search a frame whose chirp
   was missed at its expected arrival (the receiver knows the sender's turn), as the tone ACK
   already does; for 16-FSK by its own symbol energy, for a coherent rung by its pilots.
   Measured stake today: 16-FSK real vs genie 0.3-0.6 dB on fading; for a coherent rung 1.2-2.4
   dB (§8). Gate: robust_fer real rows reaching the genie rows.
3. **ACK (and CONNECT) at the new floor**: either a coherent ACK on the DSSS waveform (same
   1.1-1.5 s, ~+3.5 dB on AWGN if its estimate holds [A]) or a ~3.5 s 16-FSK ACK (+3.5 dB, -12 %
   goodput [C]). Gate: ack_probe 5 % at -15.5 dB AWGN.
4. **MSK-DSSS as the new bottom data rung** below 16-FSK R1/4 (and at R0.43 in place of 16-FSK
   R1/2): phy modulator (trivial) and receiver (this study's `dsss_wave.cpp`, ~530 lines:
   profile, fingers, LS, CV smoother, DD passes, +-8 Hz CFO search, +-250 ppm drift search),
   a rung word, rx's robust shape, the follow's ladder. CTest: FER smoke at -15 dB AWGN / -10 dB
   Good, 100 ppm drift. Gate: robust_fer rows (-15.5 AWGN, -11 Good real) and the full curves.
   Ship it with 2 and 3, not before: alone it buys only the fading data-frame gain.

What would change this: a code ~1.3 dB better than v2's turbo code at k = 480 (moves every
candidate equally); a v2 decision to send the ACK without a chirp-class floor; or the Windows
curves (§11) moving any 200-frame point here by more than its interval.


## 11. Reproduction, and the curves routed to the Windows desktop

Branch `v2-study-bottom-rung` (pushed to origin as a study branch, not a PR; HEAD be057482).
The 200-frame "final" curves ran on e6fac1eb (MSK-DSSS, 16-FSK, chirp, 64-FSK; the DSSS receiver
without `--drift` is the same code at 37d44e91) and b5acb0da (reference-phase arm); the smoke
points, clock-offset and drift runs on 37d44e91. Build:
`cmake -S . -B build -DCMAKE_BUILD_TYPE=Release` then `cmake --build build --target bottom_study
code_floor`.

`bottom_study --wave fsk16|mfsk|css|dsss|ref [--m M] [--pilot P] [--sf SF] [--passes N]
[--rate-den 2] [--frame-s S] [--chip-rate C] [--est ref|genie|known] [--drift] [--clock-ppm P]
--channel awgn|good|moderate|poor --sync genie|real --snr S1,S2,... --frames 200 --seed0 52201
--jobs J [--frame-log FILE] [--ref-proj plain|oblique]` prints one row per SNR (snr frames fails
fer lo95 hi95 chirp_miss timing_rms cfo_rms passes iters rx_ms papr). Frame f runs on seed seed0 + f
whatever the thread count. `--frame-log` appends one row per frame (snr seed ok|fail
ok|chirp_miss|decode_fail timing_err cfo_err passes iters); `--energy` prints one frame's energy
report (§1); `--wave ref --self-test` checks the oblique projection (§5).

Arms (the flags that define each):

| Arm | Flags |
| --- | --- |
| 16-FSK R1/4 / R1/2 | `--wave fsk16` / `--wave fsk16 --rate-den 2` |
| 16-FSK BICM-ID | add `--passes 4` |
| 64-FSK | `--wave mfsk --m 64 --pilot 0` |
| chirp-64 / -128 / -256 | `--wave css --m 64 --pilot 16` / `--m 128 --pilot 20` / `--m 256 --pilot 16` (BICM-ID: `--passes 4`) |
| chirp-64 at 93.75 bps | `--wave css --m 64 --pilot 20 --frame-s 5.12` |
| MSK-DSSS | `--wave dsss --sf 8 --pilot 8 --passes 3` (93.75 bps: `--frame-s 5.12`; drift search: `--drift`) |
| reference-phase | `--wave ref --chip-rate 0` / `750` / `1500` (R1/2: `--rate-den 2`; bounds: `--est genie`, `--est known`) |
| clock offset | `--clock-ppm 100` (receiving card fast), with `--sync real` |

**Full curves for the Windows desktop**: `tools/bottom_study/full_curves.sh BIN_DIR OUT_DIR
[JOBS] [pending|measured|all]` runs every arm x channel x sync x SNR grid at 200 frames, seeds
52201-52400, one file per curve, skipping a file only when it already holds its whole grid at 200
frames a point. It plans every curve first and refuses to run (exit 2) if one file name would
hold two different curves (until 2026-12-15 the pending reference-arm curves shared names with the
measured ones on other grids, so `all` silently kept whichever ran first; the pending ones are now
`ref0w` / `ref750w` / `ref1500w`, bounds `ref0wcsi` / `ref0wknown` ...). After the runs it checks
every expected file, lists the missing or short ones (MISSING / FAILED with its `.part` /
INCOMPLETE with the SNRs lacking 200 frames) and exits 1 unless all are complete; "done" is
printed only then. Group `pending` (default) is what the
Mac did not finish: the reference-phase arm at 0 / 750 / 1500 chip/s on all four channels, genie
and real, with both bounds; reference-phase and MSK-DSSS at 93.75 bps on Good / Moderate / Poor;
16-FSK BICM-ID, 64-FSK and chirp-128 real sync on Moderate / Poor; the clock-offset rows at +100
and -150 ppm. Group `measured` re-runs this note's 200-frame curves and the code floors as a
cross-machine check (code floors one file per code, `code_floor_<mode><m>_<air>.txt`). Sizes
(dry-run with a stub binary): `pending` 91 curves, 672 SNR points, 134,400 frames; `measured` 66
curves and 12 code floors; `all` 169 (the three pending reference-arm curves on the Good grid now
repeat measured ones under their own names). Rough cost of `pending`: a few
CPU-hours, about an hour on 8 threads [A, from the per-frame receiver times of §9 plus the
channel simulation]. Summarise with `python3 tools/bottom_study/summarize.py OUT_DIR` (FER 10 % / 1 % crossings,
log-interpolated). Theory: `capacity.py` (CM/BICM limits), `fading_theory.py
theory_cands_47.json|theory_cands_94.json [draws]` (MI-outage), all in `tools/bottom_study/`.
Scratch only: `cpu.sh`, `smoke/smoke.sh` in the scratch dir.


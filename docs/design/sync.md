# sync

## Purpose

Find frames in the received audio and measure what the sender's clock and dial did to them:
chirp detection, LTS/structure acquisition (M4), `CfoTracker` and `ClockTracker`. It never
decodes bits. M2 builds the dual chirp.

## Interface (M2)

- `sync/chirp.hpp`: `ChirpGeometry {low_hz, high_hz, sweep_s, gap_s, ramp_s}`; `kWideChirp`
  (300-2700 Hz, 0.5 s sweeps, 0.1 s gaps, 10 ms ramps: 1.2 s) and `kNarrowChirp` (1250-1750 Hz,
  1 s sweeps); `chirpSweep(geometry, up)`, one sweep's analytic signal; `dualChirp(geometry,
  amplitude, order)`, [first][gap][second][gap], real, a constant envelope at `amplitude` (the
  transmitter's peak) between raised-cosine ramps. `ChirpOrder` `UpDown` (the default: up, then
  down) or `DownUp`: the chirp's mark, one bit the sender sets and every receiver reads (The mark,
  below); link gives it its meaning.
- `sync/chirp_correlator.hpp`: `ChirpCorrelator`, both sweeps' statistic S * TB, sample by sample.
- `sync/sweep_tracker.hpp`: `SweepTracker`, one sweep's arrivals from its statistic.
- `sync/chirp_detector.hpp`: `ChirpDetector(geometry, false_alarms_per_hour)`; `push(audio,
  found)` appends every dual chirp completed in the audio as a `ChirpDetection {start,
  start_fraction, cfo_hz, strength, order}`; `start` is the first sweep's first sample, whichever
  its direction. Positions count the stream's samples from the first pushed.
- `sync/chirp_level.hpp`: `ChirpPlace {start, cfo_hz, order}`, a detected chirp's place;
  `chirpPower(analytic, place, geometry, noise_per_sample)`, the received chirp's squared
  envelope, and `chirpGapNoise(analytic, place, geometry)`, the channel's noise in its gaps:
  together the channel SNR on the one scale (below).
- `sync/clock_tracker.hpp` (M3): `ClockTracker`, the session's drift model. `addBurst(points)`
  takes one burst's timed members (`ClockPoint {nominal, offset}`: sender samples after the
  chirp's end, and how many receiver samples later than that the member was heard); `ratio()` is
  the receiver's samples per sender sample, rx's burst member placing (below; rx owns the
  session's tracker and times the members, docs/design/rx.md, Drift).

## The detector

- **Matched filters on the analytic signal.** A complex band filter (Kaiser, flat over the sweep's
  band, 60 dB down 100 Hz outside it) gives the band's analytic signal b; it is correlated with
  the analytic up and down sweeps (FFT convolution): c[n]. The magnitude ignores the carrier
  phase, so a CFO only moves the peak.
- **A statistic with a known noise law, at any level.** S = |c|^2 / (E_x E_t), with E_x the
  energy of b under the template and E_t the template's. With band noise alone c is circular
  Gaussian and S * TB is exponential with mean 1; TB is the sweep's duration times the band
  filter's noise bandwidth (2477 Hz wide: TB = 1239). A clean sweep gives S * TB = TB (Cauchy-
  Schwarz). S is a ratio, so no absolute level enters (SPEC, No absolute RX level).
- **The filters' rounding is noise.** A float FFT convolution of length L errs by about
  eps^2 log2(L) of its input's energy times the template's. In digital silence (a keyed
  receiver hears zeros) E_x holds nothing but that rounding, and S would be any number at all
  beside a loud signal. E_x therefore carries the rounding's energy too, scaled so the rounding
  alone reads S * TB <= 1: TB eps^2 log2(L) times the energy of every FFT block the output comes
  from. On real noise the term is 10^-10 of E_x.
- **The threshold from the false-alarm budget.** Peaks are about fs / B samples wide, so a sweep
  detector makes B independent trials a second. A budget of F false sweeps an hour gives
  P = F / (3600 B) per trial and a threshold of -ln(P) on S * TB: 16.0 for one an hour. A dual
  chirp also needs its down sweep where the CFO range puts it, so the pair's false-alarm rate is
  far below either sweep's.
- **Arrivals.** The samples above the threshold gather into clusters, one arrival with all its
  paths (a cluster closes 5 ms after its last sample above the threshold, beyond ITU Poor's 2 ms
  delay spread). Each local maximum is a path, interpolated by a parabola to a fraction of a
  sample.
- **CFO and timing from the pair.** A CFO of df moves the up sweep's peak by -df fs / k and the
  down sweep's by +df fs / k, k the sweep rate (4800 Hz/s wide: 10 samples per Hz). So
  df = (dn_down - dn_up) k / (2 fs), and the start is the mean of the two, free of the CFO, in
  either order. Two sweeps of opposite direction pair when the second lies one spacing after the
  first within the window: the CFO range (+-100 Hz, 2000 samples wide), plus the delay spread
  (240 samples: the strongest path may move between the sweeps) and 500 ppm of the spacing (the
  sound cards). The pair's order is its first sweep's direction.
- **Pairs compete for their sweeps** (Codex on #130). Every sweep may end one pair and begin
  another, so a stray sweep one spacing before a chirp, of the kind the chirp's second sweep is,
  pairs with the chirp's first sweep, and the true pair shares that sweep. A pair is decided only
  once every pair that could share a sweep with it is known: one spacing, the window and twice
  the spread after its second sweep. Of pairs sharing a sweep the stronger (the weaker of its two
  sweeps) is taken and the others dropped; a tie goes to the earlier. A pair is settled for good
  at its due, on the pairs known then taken strongest first: taken, it is a chirp; not, it alone is
  dropped, even for a rival that later loses to a pair not known yet (Codex on #130: in a chain
  of sweeps one spacing apart growing stronger, waiting on rivals' rivals chained each decision to
  the next and reported the first of four 55,345 samples past `reportLag()`; such a chain now
  keeps its strongest pair, on time, and a falling one both). A chirp missed is a retry; one
  reported late let rx judge a frame under the wrong acceptance. Before, the first pair found
  was taken: such a stray turned the chirp into one of the other order, a spacing early (measured
  with a stray at a tenth of the chirp's power, 10 dB, both orders: the wrong order 28,800 samples
  early; now the chirp, in its order, within 0.1 sample). `reportLag()` bounds how long after a chirp's start
  it is reported (the correlator's block plus that decision delay: 2.7 s wide, 5.8 s narrow):
  rx waits that long before it trusts that no chirp is still to come, and `finish()` decides what
  is pending when a recording ends.
- **Multipath: time the earliest path.** Each sweep is timed on its earliest path within 10 dB of
  its strongest and above what the strongest's own sidelobe (-13 dB) plus the noise can reach:
  (sqrt(0.05 S) + z)^2 with exp(-z^2) = 1e-4 (`pathLevel`), which binds below about 5 dB. With the
  tenth alone, noise lifted the first sidelobe (29 samples early) over it on 3.6 % of chirps at
  -10 dB and 4.6 % at -8 dB: 1.5 Hz of CFO. Now none of 500 from -14 to 0 dB (CFO rms at -8 dB
  0.32 -> 0.04 Hz); on Good at -8 dB 27 -> 18 of 200 beyond 0.3 Hz, at 20 dB the same. When the
  strongest path is used instead, paths tau apart that trade strength between the sweeps read a
  phantom CFO of tau k / 2: measured on 20 seeds each at 20 dB, 45 % of chirps on ITU Moderate
  (2.4 Hz) and on Poor (4.8 Hz). Timed on the earliest path, the phantom remains only when that
  path fades below a tenth of the strongest in one sweep and not the other: 3 of 40. The bound is
  tau k / 2 plus the paths' Doppler (5.8 Hz on Poor); the estimators after the chirp (the LTS at
  M4, DPSK's residual CFO, `docs/design/phy.md`) cover it. The earliest path is also the timing
  the OFDM cyclic prefix needs.

## The mark

`ChirpOrder` sends one bit on every chirp for free: both orders are the same two sweeps, the
same length, the same PEP, found by the same pair test, so neither costs air nor detection. link
sets it to the sender's rung epoch, so a receiver knows which geometry a burst carries before any
member decodes (docs/design/link.md). A misread needs the first sweep missed and a false sweep
of the other direction exactly where its pair would be (within the pair window, at a false-alarm
budget of one sweep an hour: about 10^-5); a chirp too weak to read is missed, not misread. A
false sweep beside both of the chirp's loses to the chirp's own pair (above).
Measured on the detector: 100 chirps per order and point (seeds 1-100), CFO -50 + 100 ((37 s) mod
101) / 100 Hz for seed s; a detection within 200 samples of the chirp's start is that chirp's,
any other an extra. 4200 chirps sent, 3905 found, none in the wrong order, no extra detection:

| Found (UpDown / DownUp of 100) | -14 dB | -13 dB | -12 dB | -11 dB | -10 dB | -9 dB | -8 dB |
| --- | --- | --- | --- | --- | --- | --- | --- |
| AWGN | 100 / 100 | 100 / 100 | 100 / 100 | 100 / 100 | 100 / 100 | 100 / 100 | 100 / 100 |
| ITU Good | 79 / 80 | 82 / 85 | 88 / 89 | 91 / 93 | 95 / 95 | 95 / 96 | 97 / 97 |
| ITU Moderate | 72 / 70 | 77 / 84 | 86 / 87 | 91 / 92 | 95 / 94 | 98 / 98 | 99 / 100 |

Each order is found as often as the other. 30 minutes of noise: no chirp of either order.
Through the whole path (`frame_probe sim --fading good --order alternate`: tx's frames, the
simulated radios and air, rx's receiver), where a session asks which frame a FAILED one was (a
Connect retry is UpDown; a first burst, DownUp): -4 to -16 dB, 2589 chirps found, every one in its
sent order, 1637 of them frames no shape decoded (no misread in 1637: under 0.2 % at 95 %). With
each shape sent in both orders, the orders decode alike (of 144 a point, UpDown / DownUp: -4 dB
99 / 107, -8 dB 50 / 51, -12 dB 19 / 21).
CTest: `chirpGivesTimingAndCfoAcrossTheRange`, `chirpIsFoundAtLowSnr`,
`aSidelobeIsNotTakenForAnEarlierPath` and `chirpCfoStaysInsideThePhantomBound` run in both orders;
`chirpsOfBothOrdersInOneStreamEachReadTheirOwn`.

## The chirp's level

The chirp leaves at the sender's PEP with a constant envelope, so its received power over the
noise in 3 kHz is the channel SNR on the one scale (SPEC), whatever modulation follows it.
`chirpPower` projects each sweep, at the detection's timing, CFO and order, on its known waveform in
1024-sample blocks: c_b = <x, t> over the block, E_b = |t|^2 there, and

    |A|^2 = sum_b (|c_b|^2 - sigma^2 E_b) / sum_b E_b^2

with sigma^2 the complex noise variance per sample.
The sigma^2 E_b term removes the noise's share of each projection, 25 % of the reading at
-12 dB. A block is 21 ms, short against the coherence time, so a fading chirp reads its
received power. A path 2 ms late reaches a block 10 Hz off (the sweep's rate times the delay)
and keeps 94 % of its power there.

The noise is read where nothing was sent: the 0.1 s gap after each sweep, in 1024-sample FFT
blocks from 1024 samples after the sweep ends (multipath and the analytic filter's tails) to
1024 before the gap ends (a payload's faded lead-in may start there), on the bins of the chirp's
band as received. The frame's own noise bins would not do: they also hold the transmitter's
distortion (peak control clips DPSK 10-14 dB under its signal), which would cap a clean
channel's reading near 12 dB.

The reading's relative spread (`chirpSnrReadingSigma`) follows from both: with q = |A|^2 / sigma^2,
the projection adds sum_b (2 E_b^3 / q + E_b^2 / q^2) / (sum_b E_b^2)^2, and the noise read on D
bins (204 wideband: four blocks of 51) adds (1 + g)^2 / D, g = sum_b E_b / (q sum_b E_b^2) the
share removed. It is 0.141 at -12 dB, 0.076 at 0 dB and 0.070 (0.3 dB) above; 200 chirps each
measured 0.141, 0.075 and 0.070.

## Sound-card drift (M3)

Two sound cards never share a clock: 20-50 ppm apart is common, cheap USB cards reach 100-200.
One dual chirp cannot tell the clocks apart from the CFO. Its raw reading includes a
deterministic term that depends on the sweep order and the relative clock error (below).
A burst is synchronized by its chirp. The receiver reads its members at the stride times
the session's ratio. Re-slicing members individually lost about 50 % of bursts on fading
(SPEC). Uncorrected, it costs: three 16-FSK members at
-10 dB through a card 200 ppm off decoded 47 of 60 (the third 9 of 20) where told the ratio
they decoded 60 of 60; DQPSK at -2 dB, 46 of 60 against 55.

- **A line per burst.** rx times each decoded member; its offsets lie on offset = c + s *
  nominal, s the clocks' rate difference, c the chirp's own timing error. Each burst keeps its
  least-squares slope and its residual: how far its members lie off the line. A multipath path
  switch moves one member, and a last member 32 samples late is a 96 ppm slope to a line through
  three evenly spaced members (their median pairwise slope is the same; Theil-Sen, the first
  design, took it for drift whenever two bursts were misread alike, which left their spread 0),
  but it leaves the middle member 10.7 samples off the line, which drift never does. A line
  steeper than 500 ppm, which no pair of cards reaches, is a misreading.
- **The session's slope is the mean over the last 8 bursts**, applied only once it differs from
  0 beyond Student's t for a two-sided 0.27 % (a 3-sigma normal tail: 236 standard errors at 1
  degree of freedom, 19.2 at 2, 4.53 at 7). The standard error is the larger of two: the bursts'
  spread (a fading channel's mean delay wanders within a burst like a slope, but unlike a clock
  not alike from burst to burst), and the members' timing noise, pooled from the bursts'
  residuals (floored at the timing's precision, 0.3 samples), carried through each line. The t
  is taken at the fewer of the two estimates' degrees of freedom. Until the residuals have two
  degrees of freedom (two bursts of three members) nothing is applied: bursts of two members
  alone never correct, since one cannot tell a switched path from drift. On AWGN 100 ppm is
  applied from the third burst.
- **The error model** is noise per member, zero-mean and independent from burst to burst. A
  misreading tied to a member's place in the burst breaks it: a last member on a path 32 samples
  late in half the bursts is taken for drift at the eighth burst in 3.7 % of sessions.
- **Measured** (three members 166k samples apart; 20,000 sessions of 8 bursts, every decision
  from the second burst on): no drift is corrected on 0.006 % of decisions under Gaussian
  misreadings of 8 samples, 0.004 % under misreadings of +-8 samples equally likely and under two
  paths 32 samples apart equally likely (by at most 61, 42 and 84 ppm), and 0.2 % under a
  per-burst wander of 40 ppm. 100 ppm is applied from the third burst on AWGN (0.3 samples), and
  by the eighth in 98.7 % of sessions under 8-sample misreadings (10 samples, ITU Good's: 87.9 %;
  200 ppm: 91.6 % by the fifth).

### Clock bias in chirp CFO and timing

Let the receiver take `1 + ε` samples per sender sample. Let `fc` be the sweep's centre
frequency, `k` its positive rate in Hz/s, and `P` the start-to-start spacing in seconds
(sweep plus gap). At zero dial offset on a single path a fast receiver sees the centre at
`fc / (1 + ε)`, a shift of `-fc ε` to first order. Both sweep centres move with the clock,
so the separation grows by `P ε`. The detector converts excess spacing to Hz by multiplying
by `k/2` for UpDown or `-k/2` for DownUp. The two terms give

    raw clock bias (Hz) = (-fc + sign * k P / 2) ε + O(ε²)
    sign = +1 for UpDown, -1 for DownUp

| Geometry | fc (Hz) | k (Hz/s) | P (s) | UpDown (Hz per unit ε) | DownUp (Hz per unit ε) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Wideband | 1500 | 4800 | 0.6 | -60 | -2940 |
| 500 Hz | 1500 | 500 | 1.1 | -1225 | -1775 |

At +100 ppm the wideband UpDown bias is only -0.006 Hz. Reversing the sweeps makes it
-0.294 Hz. At 500 Hz and +200 ppm the DownUp bias reaches -0.355 Hz against the 0.5 Hz
multipath phantom bound for a 2 ms path switch. These are distinct effects. The raw
`ChirpDetection::cfo_hz` precedes payload processing. A robust frame's
`FrameEvidence::cfo_hz` also includes any residual the demodulator removed.

**M5 design.** Once the session has certified its clock estimate, subtract the predicted
term for that geometry and order from the raw CFO used as a prior. Use the clock model's
estimate at acquisition. Without a certified ratio keep the raw prior. A fixed subtraction
would bias a matched pair of clocks and give the wrong sign when the receiver runs slow.
Keep the existing CFO bounds and CRC rules.

**Timing.** Write `T` for the duration of one sweep in seconds. The matched filter aligns
the centres of the stretched and nominal sweeps. The centre of the first sweep moves by
`T ε / 2` relative to the true start. The second moves by another `P ε` relative to its
nominal position. Averaging the peaks cancels their opposite frequency shifts. After
subtracting half the nominal spacing the detector's start, fraction included, reads late by

    raw start bias (samples) = fs (P + T) ε / 2  to first order

This term has the same sign for both orders. At 48 kHz the sensitivities are 26,400 samples
per unit ε wideband and 50,400 at 500 Hz. At +200 ppm these predict +5.28 and +10.08
samples. For a payload beginning at two spacings the correction to the nominal origin is
`fs (1.5 P - T/2) ε`. The chirp meter keeps its own coordinate.

**Calibration.** A noiseless `dualChirp` at half scale, including its gap, passed through
`dsp::Resampler` with `sim::kCardResampler` and step `1/(1 + ε)`, then `ChirpDetector`
at one false sweep per hour. Both orders and geometries, -200 to +200 ppm every 10 ppm
and leads of 0.25, 0.5 and 1 s gave 492 cases. The largest absolute departure from the
first-order law was 0.0004623 Hz, including peak interpolation and numerical error.
The largest absolute start errors against the centre prediction were 0.0040014 samples
wideband and 0.024627 samples at 500 Hz (rounded up). Independent simulated audio at
40 dB AWGN, seed 42, dial offsets -100, -50, 0, 50 and 100 Hz and clock offsets -200, 0
and +200 ppm gave start errors below 0.0036 and 0.0203 samples respectively.
Rounding the noiseless maxima up to one significant digit gives 0.0005 Hz, 0.005 samples
wideband and 0.03 samples at 500 Hz for the regression (`test_chirp_clock.cpp`, 0.75 s
lead, -200, -100, 0, +100 and +200 ppm). These tolerances apply to that fixture only.

## Measured (AWGN; 40 seeds each, CFO 12 Hz)

| SNR (3 kHz) | Found | CFO rms | Start rms |
| --- | --- | --- | --- |
| -14 dB | 40/40 | 0.074 Hz | 0.78 samples |
| -16 dB | 40/40 | 0.093 Hz | 0.99 samples |
| -18 dB | 31/40 | 0.116 Hz | 1.28 samples |
| -19 dB | 18/40 | 0.130 Hz | 1.51 samples |

Half are found at about -19 dB: S * TB = TB rho / (1 + rho) crosses 16 at an in-band SNR of
-18.9 dB, -19.7 dB in 3 kHz. The CFO and timing errors are at the Cramer-Rao bound (0.07 Hz and
0.7 samples at -14 dB). On ITU Good (100 seeds) 99 % are found at -8 dB (v1's 16-FSK floor), 95 %
at -10 dB and 88 % at -12 dB: the misses are fades of both paths.

## Open

- **16-FSK payload makes chirps.** 16-FSK puts one tone at a time on the air, and a run of
  symbols can follow a sweep closely enough to pass the threshold, which is set for noise. Through
  the detector, a two-burst transmission (three DQPSK members, then two 16-FSK R1/2 members) at
  10 dB with random payloads, 400 seeds: before the competing pairs, 159 chirps found inside the
  800 16-FSK frames (S * TB 16-23, against about 1120 for the real chirps), none in the DQPSK
  frames or the quiet; now 181 (the pair window is 13 % wider). A frame that decodes drops a chirp
  found inside it as its payload; one refused reports a frame or burst that was never sent, and
  link judges it. The physical test is open: a station sends one thing at a time, so a chirp that
  explains under 2 % of the power in its window, far above the noise floor, is a misreading.
  Tone ACKs too (2026-12-13; the data sender hears every one, a monitor all): 100 ACKs 2.5 s
  apart through rx's receiver with every robust shape, 25 false chirps at 30 dB AWGN, 10 at 10 dB
  on ITU Good, none at -5 dB, each reported as a frame that failed (S * TB 16-24). Most start
  0.2-0.3 s before an ACK: the first sweep's window holds silence and the ACK's first symbols,
  where one tone on the sweep's path explains a large share of a window that holds little else
  (one 21 ms symbol alone reads S * TB about 24, Cauchy-Schwarz over the 14 ms the sweep spends
  near its tone); the second sweep falls in the 16-FSK, whose tail is heavier than noise's (a
  minute of random 16-FSK at 40 dB peaks at S * TB 27, a minute of noise at 14). The sync is
  not the cause: ACK-like bursts with no sync make more (39 of 300, 5 CFOs) than with the
  present Costas sync (29) or the least chirp-like of the other Welch cuts (18). A candidate
  test, level-free and from the sweep alone: a chirp's correlation comes from the whole sweep, so
  its pieces (the sweep cut in M) each carry about 1/M of it, coherently; a tone's comes from
  one piece. Measured (8, 16 or 32 pieces, amplitude or energy; 100 chirps per case from AWGN
  -18 to ITU Poor 30 dB at -90..+90 Hz, against the false ones of 300 ACK-like bursts at 5-30 dB):
  it does not separate. Fading spreads a true sweep's correlation unevenly too, and the best cut
  (8 pieces, energy) puts the largest true share at 0.49 with 44 of 83 false above it. The next
  candidate is the window's own SNR: on a true chirp S * TB follows TB rho / (1 + rho) times the
  share of the strongest path, so a window holding far more than the noise floor (measured, never
  a level) whose chirp explains 2 % of it is something else on the air.

## Tests

`tests/sync`: the dual chirp's geometry; the statistic's noise law (mean 1, 1 % above 4.6) and its
independence of level; the threshold against the budget; timing and CFO across +-100 Hz; every
chirp at -12 dB within 3 samples and 0.3 Hz; no detection in a minute of noise, nor beside
digital silence; on Moderate and Poor every chirp found with its CFO within tau k / 2 plus the
Doppler; a stray sweep at a tenth of a chirp's power one spacing before it, of either kind, leaves
the chirp alone in its order and at its start (whole or pushed in pieces), and a lone sweep is no
chirp; a chirp at +-100 Hz whose second sweep comes 48 samples early or late is found in its
order; chains of 4 and 6 sweeps one spacing apart, rising or falling, pushed a sample at a time
and never finished, report every chirp within `reportLag()` of its start (the old wait on rivals'
rivals failed 11 of these checks), rising chains keeping their last pair and a falling one both; the earliest-path level on synthetic clusters, every chirp at -8 dB within 3 samples and
0.3 Hz, and both sweeps' highest sidelobe at most 0.05; the SNR reading's spread its law at -12,
0 and 20 dB. `test_clock_tracker.cpp`: 100 ppm from the third burst within 2 ppm (one burst
never trusted); 0 ppm under 8-sample misreadings significant on under 0.5 % of 14,000 decisions,
by under 200 ppm; 100 ppm under them significant in 95 % or more of 2000 sessions, its interval
missing in under 0.6 %; a lone member, a 603 ppm line and a middle member 200 samples off move
nothing; a last (or first) member 32 samples late in two or three bursts misread alike is not
drift, while a ramp with the same ends is from its third burst; eight bursts of two members
never correct; the model follows eight bursts at -50 ppm after eight at +100.

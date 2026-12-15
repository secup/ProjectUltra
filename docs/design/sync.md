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
- `sync/chirp_noise.hpp`: the statistic's noise law (`sweepCrossingRate`, `falseChirpRate`) and
  the two thresholds it gives (`chirpThresholds`, Fading: the two sweeps' evidence, below).
- `sync/chirp_detector.hpp`: `ChirpDetector(geometry, false_chirps_per_hour)` (a station passes
  `kFalseChirpsPerHour`), or with its `ChirpThresholds` given outright; `push(audio,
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
- `sync/burst_places.hpp` (M5): `ofdmChirp(geometry)`, an OFDM geometry's anchor chirp, and
  `ofdmBurstPlaces(member_shape, members, descriptor_samples)` -> `OfdmBurstPlaces`: the anchor's
  length (`anchorSamples`, the dual chirp as rendered), the descriptor's, phy's frame length per
  member, and `memberStart(k)` / `end()` from the chirp's first sample on the sender's clock. tx
  renders a burst at these places and rx reads it at them (rx scales them by the clock ratio); the
  band filter's lead and tail are tx's and lie outside them.

## The detector

- **Matched filters on the analytic signal.** A complex band filter (Kaiser, flat over the sweep's
  band, 60 dB down 100 Hz outside it) gives the band's analytic signal b; it is correlated with
  the analytic up and down sweeps (FFT convolution): c[n]. The magnitude ignores the carrier
  phase, so a CFO only moves the peak.
- **A statistic with a known noise law, at any level.** S = |c|^2 / (E_x E_t), with E_x the
  energy of b under the template and E_t the template's. With band noise alone c is circular
  Gaussian and S * TB is approximately exponential with mean near 1. TB is the
  sweep's duration times the band
  filter's noise bandwidth (2477 Hz wide: TB = 1239). A clean sweep gives S * TB = TB (Cauchy-
  Schwarz). S is a ratio, so no absolute level enters (SPEC, No absolute RX level).
- **The filters' rounding is noise.** A float FFT convolution of length L errs by about
  eps^2 log2(L) of its input's energy times the template's. In digital silence (a keyed
  receiver hears zeros) E_x holds nothing but that rounding, and S would be any number at all
  beside a loud signal. E_x therefore carries the rounding's energy too, scaled so the rounding
  alone reads S * TB <= 1: TB eps^2 log2(L) times the energy of every FFT block the output comes
  from. On real noise the term is 10^-10 of E_x.
- **Thresholds.** Each sweep's S × TB must reach the level noise anywhere in
  the pair window reaches with probability 0.01 (11.26 wide, 11.87 at 500 Hz),
  and the two sweeps together the level at which noise makes 0.01 false chirps
  an hour (31.88 wide, 30.57 at 500 Hz): C, derived in Fading: the two sweeps'
  evidence, below. Until then each sweep alone had to reach
  `u = ln(3600 B / F)` with F = 1 (16.004 wide, 14.547 at 500 Hz), a nominal
  sweep setting under a budget of one false pair an hour. The measurements
  below (Noise-only, Longer control) are of that detector. A lone sweep can
  compete for a partner but emits no chirp. Count clusters in each direction
  too.
- **Why peaks occur more often.** Correlations at neighbouring starts use
  nearly the same audio. For a differentiable unit-power circular Gaussian
  process Y with central spectral second moment m₂ in Hz², X = |Y|² has
  density exp(−u). At X = u its derivative has Gaussian variance 8π² m₂ u.
  The mean positive derivative times the density (Rice's upcrossing formula)
  gives `exp(−u) sqrt(4π m₂ u)` crossings per second. In a rectangular
  band of width B this is B exp(−u) times sqrt(πu/3), about four times the
  independent-trial estimate at u = 16.
- With the actual finite sweeps, the power spectrum is proportional to
  `|H_band H_matched|²`. A 262144-point transform of the zero-padded taps
  gives sqrt(m₂) = 675.35 and 142.42 Hz. Holding the denominator at its
  noise mean gives statistic means g = 0.99973 and 0.99935 (cascade energy
  divided by template energy). Substituting u/g predicts **3.85 and 3.30
  upcrossings per hour** per direction. Sampling, rolling normalization and
  grouping excursions into clusters change that rate. Measure pairs directly.
- **Noise-only measurement.** Use `sim::Random(seed).child("noise-only")`
  for uninterrupted unit Gaussian audio. Count starts in the interior after
  excluding `reportLag()` at each end. Seed 2001 gave 10 up and 8 down
  clusters wide in three hours (3.33 and 2.67/h), 10 and 4 at 500 Hz
  (3.33 and 1.33/h). Neither detector emitted a pair. Zero in t hours
  gives a one-sided 95% Poisson upper rate of −ln(0.05)/t, or 0.999/h
  for each geometry here. The two searches share noise. Do not pool them.
- **Longer control.** Three fresh ten-hour streams (seeds 5001 to 5003)
  gave wide up/down counts of 38/34, 47/29 and 25/45. At 500 Hz the counts
  were 31/26, 28/24 and 26/30. Thus 30 hours gave 3.67/3.60 clusters per
  hour wide and 2.83/2.67 at 500 Hz. Neither geometry produced a pair.
  The corresponding upper rate is 0.0999 pairs/h per geometry. This is a
  model-based limit on stationary noise. It does not cover interference.
- **Arrivals.** The samples above the threshold gather into clusters, one arrival with all its
  paths (a cluster closes 5 ms after its last sample above the threshold, beyond ITU Poor's 2 ms
  delay spread, or 10 ms after its earliest path). Each local maximum is a path, interpolated by
  a parabola to a fraction of a sample. The span counts from the earliest path, not from the
  first sample above the threshold: before it lie a sidelobe or the skirt of a path that Doppler
  smeared (kappa = fs / k samples per Hz: 10 wide, 96 at 500 Hz, so ITU Poor's 1 Hz spreads a
  500 Hz path over about 100 samples each way). Counted from the first sample, a strong 500 Hz
  arrival on fading split in two and the half holding the strongest path paired on its own (M:
  20, 35 and 58 extra detections in 200 chirps at 20 dB on Good, Moderate and Poor; now 0, 0
  and 7; Fading, below).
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
  the spread after its second sweep. Of pairs sharing a sweep the one with the most evidence (its
  two sweeps' S * TB summed, the likelihood ratio for two independent unknown gains; until the
  fading fix, the stronger weaker sweep) is taken and the others dropped; a tie goes to the
  earlier. A pair is settled for good at its due, on the pairs known then taken most evidence
  first: taken, it is a chirp; not, it alone is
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
- **The phantom bound** (`phantomBoundHz`, `chirp.hpp`) is the timing term alone at the design
  delay (`phy::kDesignDelayS`, 2 ms, the delay the CP is sized for): tau k / 2, 4.8 Hz wideband
  (2400 Hz in 0.5 s) and 0.5 Hz at 500 Hz (500 Hz in 1 s). It is what an LTS residual may move an
  uncertified CFO by (docs/design/rx.md, OFDM step 3). Measured through the detector at 40 dB,
  the second sweep alone 96 samples late or early, both orders and both geometries: read within
  two samples' worth of timing of the bound, the two shifts in opposite senses
  (`aPathSwitchAtTheDesignDelayReadsThePhantomBound`). The 5.8 Hz above is a different quantity,
  the chirp CFO's error on fading (this bound plus the paths' Doppler), which the detector's
  fading test allows. SPEC's CFO acquisition said 4.9 Hz, "from the chirp's autocorrelation",
  with no derivation behind it; it now reads this bound, derived from v2's chirp and measured
  through v2's detector. The bound is taken at the design delay, not the CP: a path switch's
  tau is the channel's, and the CP at 500 Hz (192 samples, 4 ms: it doubles with the FFT) is
  longer than the design channel needs. With the narrow sweep (500 Hz in 1 s, kappa = fs / k =
  96 samples per Hz) that is 96 / (2 x 96) = 0.5 Hz; at the 4 ms CP it would be 1.0 Hz.
- **What the bound does not settle.** 2 ms is the specification's channel, not a physical limit:
  a disturbed path spread further fakes more, and its residual then lies beyond the bound, where
  it is the retry's hypothesis, judged by the CRC (rx.md, OFDM step 6), not lost. Whether a bound
  should gate the LTS correction at all, and how often a wrong residual passes it on fading
  (Good, Moderate, Poor), is measured with the sync cost (rx.md), not assumed: until then the
  bound is a hypothesis with a derivation, not a result.

### Fading: the two sweeps' evidence

**Status: not merged.** The pair test below recovers about half the chirps fading lost, but it
lets the station's own 16-FSK audio make false chirps far more often: in
`test_receiver_marks.cpp`'s scenario (a DQPSK burst, then a 16-FSK burst whose second member
rx does not read, 10 dB) 41 events beyond the frames' in 40 seeds against 1 under the old rule,
one of them a false UpDown mark read as a three-member burst. 16-FSK's statistic has the noise's
mean (1.0 to 1.3 over 0.25 s) but not its tail (largest value 10 to 22 per 0.25 s against 5 to 9
for noise and DQPSK), so the noise law does not price it. A test on the local mean does not
remove it (151 -> 105 per 100 frames at 10 dB); one on the sweep's coherence over K segments
does not separate it at the weak sweep's level (G8 of the false sweeps 2.5 to 4.2 of 8, a weak
chirp's about 5 with noise). Open until the station's own waveforms are priced too.

SNRs are PEP over the noise in 3 kHz. **M** measured, **C** computed from a stated law, **A**
assumed.

**What a missed chirp was (M).** `robust_fer --rung 1` (16-FSK R1/4), 200 frames a point, seeds
56601-56800, dial 7.3 Hz, 0 ppm. A frame's chirp is missed when rx reports no event within 4800
samples of its true start. A scratch probe ran the same frames through `sim::Air` 1 ms at a time
into the same `RobustReceiver`, read the path's two tap gains every millisecond (the truth), and
ran a second correlator, trackers and detector on the audio rx heard; it reproduced every point's
decoded and found counts. Every miss by cause:

| Channel | Missed, -12 to -4 dB | 1 no pair | 2 wrong order | 3 timing or CFO | 4 not reported | 5 decode time |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Good | 27 15 8 7 5 3 2 0 0 | 67 | 0 | 0 | 0 | 0 |
| Moderate | 31 21 15 8 3 1 1 1 1 | 82 | 0 | 0 | 0 | 0 |
| Poor | 15 11 6 4 4 2 2 0 0 | 44 | 0 | 0 | 0 | 0 |
| AWGN (-14 to -10) | 0 0 0 0 0 | 0 | 0 | 0 | 0 | 0 |

1: no pair formed anywhere near the start. 2: a pair there in the other order. 3: a pair formed
off the start or at the wrong CFO. 4: the detector paired it and rx reported nothing. 5: rx
dropped a candidate for decode time: none by construction, `robust_fer` runs rx offline (a
station's decode time is its caller's, rx.md). In the no-pair misses one sweep reached the 16 each
sweep had to reach alone and the other did not in 46 of 67 on Good, 78 of 82 on Moderate and 44
of 44 on Poor; in the rest neither did.

**The channel (C).** A sweep's statistic holds the two paths as two peaks tau apart (24, 48 and
96 samples on Good, Moderate and Poor), resolved: the compressed pulse is fs / B = 20 samples
wide. A path of mean power g reads S * TB of about TB rho g / (1 + rho G) (rho the SNR in the
detector's noise bandwidth, G the band's mean gain). Each tap is Gaussian with a Gaussian Doppler
spectrum of spread 2 sigma_f (0.1, 0.5 and 1 Hz), so its amplitude keeps a correlation
exp(-2 pi^2 sigma_f^2 dt^2): over the 0.6 s between the sweeps' centres 0.98, 0.64 and 0.17
(power 0.965, 0.41 and 0.03), and within one 0.5 s sweep 0.998, 0.95 and 0.84 of its power stays
coherent on average. On Good the two sweeps fade together: the chirp has the two paths' frequency
diversity and almost no time diversity. On Poor they fade independently. The two sweeps' noise is
independent on every channel (they read audio a gap apart). The detector used none of this: each
sweep alone had to reach 16 on its strongest path, so one faded sweep lost the chirp whatever the
other read.

**Detector or channel (C from M).** From each frame's truth (each path's power over each sweep),
400 noise draws per frame give each rule's expected misses. The ideal detector sums both paths of
both sweeps with their delays known (a genie on the delay profile, so a bound), at the same false
chirp rate: 38.9 at 0.01 an hour (41.6 at the old rule's 0.0009).

Misses in 200 at -12 / -10 / -8 dB (the models take each path's coherent power over each sweep,
the squared mean of its gain):

| Channel | Measured, old rule | Model, old rule | Measured, this rule | Model, this rule | Ideal |
| --- | --- | --- | --- | --- | --- |
| Good | 27 / 8 / 5 | 27.7 / 12.8 / 5.6 | 17 / 6 / 2 | 19.8 / 8.2 / 3.2 | 13.3 / 5.3 / 1.2 |
| Moderate | 31 / 15 / 3 | 31.6 / 15.4 / 6.4 | 17 / 5 / 1 | 19.0 / 8.2 / 3.1 | 4.1 / 0.4 / 0.0 |
| Poor | 15 / 6 / 4 | 37.6 / 19.4 / 10.4 | 7 / 4 / 1 | 22.9 / 11.9 / 6.7 | 5.0 / 2.3 / 1.0 |

The model reproduces the old rule's misses on Good and Moderate. On Poor it overcounts them: there
a tap's phase turns within the sweep (1 Hz), which moves its compressed peak by kappa samples per Hz
more than it spreads it, so the coherent power understates what the peak search finds (with each
path's full mean power instead the old rule's model gives 13.4 at -12 dB against 15 measured).
The gap was the detector's, in two parts. Each sweep had to reach 16 alone: closed here (on Good
and Moderate the model of this rule and the measurement agree within 3 frames). Each sweep is
timed on one path where the ideal sums both: open, and largest on Moderate, whose two paths fade
apart (4 misses ideal, 17 measured at -12 dB).

**The pair test.**

- **Each sweep stands above the noise in its pair window.** Noise crosses a level u in one sweep's
  statistic at Rice's rate B sqrt(pi u / 3) exp(-u) per second (B the swept band; an upper bound
  for the ramped sweep, Why peaks occur more often, above). Over the window both ways, T_w =
  2 W / fs (94 ms wide, 811 ms at 500 Hz), each sweep's threshold u_t is where that rate times
  T_w is `kPartnerNoiseProbability` = 0.01: 11.26 wide, 11.87 at 500 Hz (C). A weak sweep at u_t
  keeps its own place (timing, CFO) against a noise peak in its window but 1 % of the time, less
  above it. The same 1 % is the chance that a sweep without a partner (a lone survivor, or any
  other sweep-like cluster) takes noise as one, in each order: a chirp at a random CFO, which
  costs one decode per shape (What it costs, below).
- **The two together reach what noise would not.** S_up + S_down >= u_p, set so that noise makes
  `kFalseChirpsPerHour` = 0.01 false chirps an hour. A false chirp is two independent excursions
  one spacing apart; a peak at x has density at most B sqrt(pi / 3) sqrt(x) exp(-x), and
  sqrt(x y) <= (x + y) / 2, so per hour, both orders,

      F <= 2 * 3600 * T_w * (pi B^2 / 6) * exp(-c) * ((c - 2 u_t)(c + 1) + c + 2),  c = max(u_p, 2 u_t)

  (C, `falseChirpRate`): u_p = 31.88 wide and 30.57 at 500 Hz. 0.01 an hour is a tenth of what a
  30-hour noise run bounds (none in 30 hours: 0.1 an hour), so a run ten times as long can confirm
  it. The old rule (16 each) sits at 0.0009 an hour by the same law.
- **Pairs compete on the sum** (the likelihood ratio for two independent unknown gains), as
  above.

**Measured after (M).** `robust_fer`, same frames:

| Channel | Missed chirps, -12 to -4 dB: before | after | Decoded at -12 / -11 / -10 dB: before | after |
| --- | --- | --- | --- | --- |
| Good | 27 15 8 7 5 3 2 0 0 (67) | 17 8 6 4 2 1 0 0 0 (38) | 77 / 115 / 145 | 81 / 119 / 146 |
| Moderate | 31 21 15 8 3 1 1 1 1 (82) | 17 12 5 3 1 1 1 1 1 (42) | 58 / 129 / 175 | 64 / 137 / 185 |
| Poor | 15 11 6 4 4 2 2 0 0 (44) | 7 4 4 2 1 1 0 0 0 (19) | 38 / 133 / 186 | 40 / 138 / 188 |
| AWGN (-14 to -10) | 0 | 0 | 0 / 21 / 198 (-14 / -13 / -12) | the same |

No point decoded fewer. 50 % FER moved -11.39 -> -11.50 dB on Good, -11.40 -> -11.51 on
Moderate, -11.32 -> -11.37 on Poor; 10 % FER -8.16 -> -8.37, -9.75 -> -10.18, -10.20 -> -10.28;
AWGN identical. Most recovered chirps belong to frames too faded to decode (at -12 dB on Good,
10 more chirps and 4 more frames).

Every miss left is still a pair never formed: 38, 42 and 19 on Good, Moderate and Poor, none in
causes 2 to 5. No found frame's CFO was off by more than the wideband phantom bound plus Poor's
Doppler (5.8 Hz). Extra detections in the frames' audio went from 0 to 8, 2 and 2 in 1800 frames on
Good, Moderate and Poor (0 on AWGN), all inside frames that decoded, whose own chirps end without
an event (rx.md).

Dual chirps alone (`sim::Path`, 200 chirps a point, both orders, 7.3 Hz, seeds 56601-56800,
before -> after):

| | -18 dB | -16 dB | -14 dB | -12 dB | Extra detections, 0 / 20 dB |
| --- | --- | --- | --- | --- | --- |
| Wide AWGN | 166 -> 194 | 200 | 200 | 200 | 0 / 0 -> 0 / 1 |
| Wide Good | 80 -> 100 | 127 -> 142 | 156 -> 167 | 176 -> 183 | 0 / 0 -> 0 / 1 |
| Wide Moderate | 55 -> 81 | 105 -> 132 | 145 -> 168 | 175 -> 190 | 0 / 0 -> 0 / 1 |
| Wide Poor | 48 -> 76 | 94 -> 130 | 146 -> 169 | 173 -> 186 | 0 / 0 -> 0 / 1 |
| 500 Hz AWGN | 200 | 200 | 200 | 200 | 0 / 0 |
| 500 Hz Good | 129 -> 139 | 155 -> 159 | 170 -> 174 | 180 -> 183 | 0 / 20 -> 0 / 0 |
| 500 Hz Moderate | 125 -> 146 | 161 -> 170 | 174 -> 183 | 189 -> 192 | 1 / 35 -> 0 / 0 |
| 500 Hz Poor | 139 -> 156 | 173 -> 181 | 190 -> 194 | 198 -> 199 | 12 / 58 -> 0 / 7 |

No wrong order anywhere. Of the chirps found in place (within 200 samples, in order), on every row
from -18 to 20 dB the CFO error's 95th percentile moved by at most 0.11 Hz, its maximum by at most
0.45 Hz (wide Moderate at -16 dB, 2.62 -> 3.07 Hz, a newly found weak chirp, inside the phantom
bound plus Doppler and noise), its rms by at most 0.16 Hz (at -18 to -14 dB, where the newly found
chirps are the weakest), the start error's 95th percentile by at most 2.6 samples; at 0 and 20 dB
they are the same within 0.002 Hz (wide Poor at 20 dB: 95 % 4.87 Hz, most 6.04 Hz before and after;
500 Hz Poor 0.86 and 1.74 Hz).

OFDM's chirp (`sync_cost --rung 4`, QPSK R1/4, 200 frames a point from seed 56601, 7.3 Hz, PEP
-3 / 0 / 5 / 20 dB, Good and Poor, both geometries, before -> after): every point decoded the same
frames, acquired and handed. Missed chirps went 2 -> 1 and 1 -> 0 wide on Good at -3 and 0 dB. At
500 Hz on Poor the false events went 41 -> 14 at 20 dB and 25 -> 2 at 5 dB (companions 34 -> 1 and
23 -> 0: the split arrivals the tracker no longer makes; others 7 -> 13 and 2 -> 2), and the
reversed or 33-43 Hz placements among them 22 and 16 -> 0 and 0 at 20 dB.

**Noise alone (M).** `sync_cost --noise-seconds 108000` (the noise-only substream of seed 56601
wide, 56602 at 500 Hz), the station's detector: no false chirp in 30 hours in either geometry, a
one-sided 95 % bound of 0.0999 an hour, the same bound the old detector's 30 hours gave. Each
sweep's clusters at its threshold: 353 and 353 an hour wide at 11.26 (Rice: 383), 38.6 and 41.3
at 500 Hz at 11.87 (Rice: 44.4). The pair law's 0.01 an hour takes 300 hours to confirm (ten
seeds per geometry); `tests/sync` checks the law itself where pairs are countable (7 / 19:
45 pairs in four minutes against a bound of 92) and none at the production thresholds.

**What it costs (M).** Noise is not the only thing that crosses u_t:

- *A companion for a sweep-like cluster.* The 1 % per order above, measured as extra detections: 1
  in 200 chirps at 20 dB on each wide channel (a junction of the chirp's own sweeps: the up
  template's end over the down sweep's start, both at the band's edge, reads S * TB of 20-40 at high
  SNR, and noise in its window reached 11.26), and 1 to 2 in 200 below -10 dB on wide Moderate and
  Poor and 500 Hz Poor (a lone surviving sweep). Each is a candidate at a random CFO that fails its
  check: a decode per shape and a `FrameFailed`.
- *Structured audio.* 16-FSK payload and tone ACKs are not noise; their statistic passes a noise
  threshold far more often (rx.md, A decoded frame holds the channel). False chirps per 100 frames
  or ACKs sent back to back, before -> after:

  | Per 100 (300 each, seeds 56601-56603) | 0 dB | 10 dB | 20 dB | 30 dB |
  | --- | --- | --- | --- | --- |
  | 16-FSK R1/4 payload, AWGN | 0.3 -> 9.7 | 42 -> 151 | 58 -> 203 | 60 -> 204 |
  | 16-FSK R1/4 payload, Good | 3.7 -> 15.7 | 50 -> 164 | 71 -> 226 | 76 -> 236 |
  | Tone ACK, AWGN | 1.0 -> 2.7 | 19 -> 59 | 27 -> 77 | 28 -> 77 |
  | Tone ACK, Good | 0.7 -> 5.7 | 15 -> 53 | 24 -> 74 | 27 -> 77 |

  A decoded frame's own payload chirps end without an event (rx.md), so on DATA they cost only
  where a frame fails, which at these SNRs is rare; a sender hears the peer's tone ACKs, where
  each is a decode per shape. These existed before at a third of the rate; a test on the
  statistic's local level around the peak (a payload's plateau sits at 2.5-5 times the noise
  mean, a chirp's at the noise's) is the principled answer and is not built.

**What remains (C, M).** At -12 dB the ideal detector misses 13 on Good and 4 on Moderate where this
one misses 17 and 17: it sums both paths of each sweep, this one takes the strongest. Summing a
cluster's paths needs the noise law of a sum over the cluster's lags, not built. And a sweep faded
into the noise is beyond any two-sweep rule: on Moderate seed 56611 the down sweep's paths sat 19
and 16 dB under the mean and read S * TB 3.6 to 7.6 from -9 to -4 dB while the up sweep read 92 to
229. Such a frame needs to be found on one sweep, which gives timing only with the CFO known (a
session's), or a third sweep.

## The mark

`ChirpOrder` sends one bit on every chirp for free: both orders are the same two sweeps, the
same length, the same PEP, found by the same pair test, so neither costs air nor detection. link
sets it to the sender's rung epoch, so a receiver knows which geometry a burst carries before any
member decodes (docs/design/link.md). Distinguish a wrong order at the frame's
origin from a companion a sweep spacing away. The latter can follow a miss.
Measured on the detector: 100 chirps per order and point (seeds 1-100), CFO -50 + 100 ((37 s) mod
101) / 100 Hz for seed s; a detection within 200 samples of the chirp's start is that chirp's,
any other an extra. 4200 chirps sent, 3905 found, none in the wrong order, no extra detection:

| Found (UpDown / DownUp of 100) | -14 dB | -13 dB | -12 dB | -11 dB | -10 dB | -9 dB | -8 dB |
| --- | --- | --- | --- | --- | --- | --- | --- |
| AWGN | 100 / 100 | 100 / 100 | 100 / 100 | 100 / 100 | 100 / 100 | 100 / 100 | 100 / 100 |
| ITU Good | 79 / 80 | 82 / 85 | 88 / 89 | 91 / 93 | 95 / 95 | 95 / 96 | 97 / 97 |
| ITU Moderate | 72 / 70 | 77 / 84 | 86 / 87 | 91 / 92 | 95 / 94 | 98 / 98 | 99 / 100 |

Each order is found as often as the other. 30 minutes of noise: no chirp of either order.
Through the whole path (tx's frames, the simulated radios and air, rx's receiver), where a session
asks which frame a FAILED one was (a Connect retry is UpDown; a first burst, DownUp): `frame_probe
sim --fading good --order alternate --snr-db S --seed K` at the default 7.3 Hz dial, `--repeats 5`
at S = -6 to -16 dB (step 2) with K = 21-28, and `--repeats 6` at S = -4 to -12 dB with K = 31-38
(2880 frames played). Each chirp found is matched one to one to the frame played there: 2610
placed, none near no frame, none second at a frame, 270 played frames with no chirp found. Every
one of the 2610 was read in its sent order, 1729 of them frames no shape decoded. No misread in
1729 bounds the misread rate below 0.18 % (one-sided 95 %, 1 - 0.05^(1/1729)) if the frames are
independent; within a sweep each seed's channel and noise repeat across the levels, so they are
not quite. With
each shape sent in both orders, the orders decode alike (of 144 a point, UpDown / DownUp: -4 dB
99 / 107, -8 dB 50 / 51, -12 dB 19 / 21).
CTest: `chirpGivesTimingAndCfoAcrossTheRange`, `chirpIsFoundAtLowSnr`,
`aSidelobeIsNotTakenForAnEarlierPath` and `chirpCfoStaysInsideThePhantomBound` run in both orders;
`chirpsOfBothOrdersInOneStreamEachReadTheirOwn`.

### Wrong order and a lone surviving sweep

The counts and rates in this section are of the rule before the pair test (each sweep 16 alone);
the epoch bound below holds for any threshold. Under the pair test fewer chirps lose a sweep (the
weak one pairs from 11.26), and a sweep left alone takes a noise companion with about
`kPartnerNoiseProbability` per order: from the clusters measured at the sweep threshold, 353 an
hour over 94 ms is 0.0092 wide, 40 an hour over 811 ms 0.0090 at 500 Hz (M from C; Fading: the two
sweeps' evidence, What it costs).

Repeat the table above with the same seeds and `test_chirp_detector.cpp`'s
received audio, also at 500 Hz. Count sweep clusters within 240 samples of
each true CFO-shifted peak. No wrong order or extra pair in 8400 trials.
The two sweeps fade together, so count **exactly one** survivor directly.
With one sweep missing, an unrelated sweep on the other side of the survivor
can make a companion of the opposite order. For half-window W, sample rate
fs and the missing direction's cluster rate λ per hour, a stationary Poisson
model independent of the chirp gives the following opportunity probability.

    p = 1 − exp(−λ × 2W / (3600 fs))

W is 2255 wide and 19467 at 500 Hz, intervals of 94.0 and 811.1 ms.
Weight p by the fraction of transmissions missing only that direction
and sum both directions. Each entry below gives **pair misses / one survivor /
estimated companion opportunities per million transmissions**. The first two
counts are out of 200 (100 seeds, both orders). Use the three-hour rates
above. AWGN gave zero misses at all seven levels in both geometries.

| Geometry and channel | −14 dB | −13 dB | −12 dB | −11 dB | −10 dB | −9 dB | −8 dB |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Wide Good | 41/20/8.5 | 33/19/7.6 | 23/14/5.5 | 16/11/4.4 | 10/6/2.3 | 9/5/1.9 | 6/5/2.0 |
| Wide Moderate | 58/50/19.7 | 39/37/14.4 | 27/27/10.5 | 17/17/6.6 | 11/11/4.3 | 4/4/1.6 | 1/1/0.3 |
| 500 Hz Good | 30/24/65.3 | 23/22/55.6 | 16/16/46.5 | 9/9/24.8 | 8/8/23.3 | 6/6/20.3 | 4/4/12.8 |
| 500 Hz Moderate | 19/19/55.6 | 9/9/24.8 | 4/4/12.8 | 4/4/12.8 | 4/4/12.8 | 2/2/5.3 | 1/1/1.5 |

At −14 dB on Good the three-hour rates give 8.5 and 65.3 per million.
Substituting the independent 30-hour rates gives 9.6 and 74.5. These are
modelled opportunities within the missed population. Adding them
to the miss count would charge those transmissions twice. Noise alone cannot
price a competitor during payload, a false pair sharing neither true sweep,
or displacement of a valid pair by a stronger one.

**Which can reach the epoch decision?** Associate an OFDM pair only when
its payload origin lies within one receive-clock CP of truth. Let D be
the sweep spacing. If the first sweep survives, the spurious sweep must
precede it to reverse the order. For a second survivor it must follow.
The detector's midpoint then moves by ±D plus the surviving peak's error
and at most W/2. At nominal clock, allowing 100 Hz of dial error and 240
samples of peak displacement gives a minimum absolute error of

    D − 100 fs/k − 240 − W/2

with k in Hz/s. That is over 26432 samples wide or 33226 at 500 Hz.
Neither 96 nor 192 samples of CP can cover it. Even a perfect CFO therefore
leaves zero placements in the joint timing and CFO tolerance for this
mechanism. This bound requires a genuine surviving peak within the stated
range. It cannot exclude all causes of wrong order.

**Reader control.** Windows Release, reader `849be4a1`, TX `48c357fe`.
Rung 13, 40 dB AWGN, +7.3 Hz, zero ppm, peak control
2.1 and four passes, both orders and geometries, seeds 5101–5104. All 16
correct placements decoded. Recover each surviving lag from the measured
pair. Inject the companion origin and CFO into the reader, keeping the same
audio with sufficient tail. Perturb the spacing by −W, −W/2, 0, W/2, W
and the values reproducing the measured CFO and one sample below that
spacing. Of 224 planted placements, zero were within one CP and zero were
accepted. The closest errors were 27599 samples wide and 42366 narrow.
65 placements reached the CRC (1552 checks, no pass). The other 159
stopped earlier. This tests the reader's response to specified placements.
It gives no guarantee against CRC collisions.

## The chirp's level

The chirp leaves at the sender's PEP with a constant envelope, so its received power over the
noise in 3 kHz is the channel SNR on the one scale (SPEC), whatever modulation follows it.
`chirpPower` projects each sweep, at the detection's timing, CFO and order, on its known waveform in
1024-sample blocks: c_b = <x, t> over the block, E_b = |t|^2 there, and

    |A|^2 = sum_b (|c_b|^2 - sigma^2 E_b) / sum_b E_b^2

with sigma^2 the complex noise variance per sample.
At 500 Hz the chirp's plateau leaves 0.227 dB under the PEP: tx's band filter at its 50 Hz
transition makes the cut sweep overshoot 2.6 % at its ramps, and tx places the chirp so that its
filtered peak is the PEP (the final limit never cuts it; tx.md; 0.107 dB at 100 Hz); the
channel SNR reads that much low there, uncorrected (SPEC, One SNR scale); 0.0075 dB wideband.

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
(measured at one false sweep per hour; a noiseless chirp's peaks stand far above either rule). Both orders and geometries, -200 to +200 ppm every 10 ppm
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

### Chirp lock error (measured)

The strongest detection from `sync::ChirpDetector` was compared with the true start over
200 seeds per point in the 2026-12-13 lock-error matrix. The spread about the mean,
`sqrt(rms² - mean²)`, was under one sample on AWGN throughout that matrix. On ITU Good
it was 9.8 samples wideband at -6 dB and 14.4 samples at 500 Hz. On ITU Poor at -6, 0,
10 and 20 dB, respectively, it was 25.7, 19.6, 18.4 and 17.1 samples wideband, and 42.8,
45.1, 46.6 and 46.6 samples at 500 Hz.

The fixed two-path cases had little spread (at most 1.5 samples at 500 Hz) except when
the wideband lock switched paths on `fixed10`. At -6 dB the mean was +80.2 samples and
the rms 84.4, giving a spread of 26.3 samples. At 0 dB the mean was +7.7 and the rms
17.6, giving 15.8 samples. At 10 and 20 dB the mean was +1.6 and the spread about 0.1.
A fitted intercept absorbs a constant bias. `frame_probe` uses the largest measured
spread for each geometry, rounded up to 27 samples wideband and 47 at 500 Hz.
Doppler can move a lock outside the path-delay interval.

## Open

### First arrival for OFDM (proposal, no receiver change)

**M5 decision for Good and Moderate.** Defer the first-arrival search
proposed in #176. At wideband CP 128, rung 13, the 24-sample FFT advance
absorbs Good's second path within the +0.5 dB budget. Late locks at +19 to
+23 samples still cost frames. Neither channel warrants adding a search,
its buffers or its decision delay on the evidence below.

With prefix C, path span D and advance a, a start error x puts the FFT in
the ideal cyclic interval when `D − C ≤ x − a ≤ 0`. On Good this allows
−80 to +24 samples. A lock on the second path, 24 samples late, just fits.
On Moderate the interval is −56 to +24. Its second path at +48 falls outside.
These are ideal limits before filtering and fractional timing errors.

**Recheck.** Windows Release, `sync_cost --rung 13 --geometry wide`, both
orders. At each level use seeds 51101–51300 in both arms with
`--seed 51101 --frames 200 --dial-hz 7.3 --clock-ppm 0 --tx-clip 2.1,4`.
The clip setting is provisional. In dB PEP over noise in 3 kHz use
`--snr-db 23,24,25,25.9,26,26.1,27,28,29,30,32` on Good and
`--snr-db 23,24,25,26,26.1,26.2,26.3,26.4,27,28,29,30,32` on Moderate.
Shift is acquired minus handed at 50% FER. U is the one-sided 95% upper
bound from 10,000 paired resamples of whole seed histories.
The budget uses U plus the unresolved grid distance, with strict neighbours
even at an exact hit ([paired sweep](tools.md#interpreting-the-paired-sweep)).
A and H are the acquired and handed thresholds with their strict grid
brackets. The last two columns give the interpolated SNR at 10% handed FER
and the acquired FER there. All numeric columns except the last are in dB.

| Channel and order | A [bracket] | H [bracket] | Shift | U | U with grid | Handed 10% | Acquired FER |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Good UpDown | 26.0333 [26.0, 26.1] | 26.0000 [25.9, 26.1] | 0.0333 | 0.0884 | 0.2551 | 31.41 | 9.79% |
| Good DownUp | 26.0250 [26.0, 26.1] | 26.0000 [25.9, 26.1] | 0.0250 | 0.0619 | 0.2369 | 31.41 | 10.15% |
| Moderate UpDown | 26.2000 [26.1, 26.3] | 26.2000 [26.1, 26.3] | 0.0000 | 0.1500 | 0.3500 | 30.80 | 10.00% |
| Moderate DownUp | 26.1833 [26.1, 26.2] | 26.2000 [26.1, 26.3] | -0.0167 | 0.1167 | 0.2333 | 30.80 | 10.20% |

The measurement build was local commit `0f762c2b`, the strict-neighbour
fix on `ae2ef628` plus the CP 128 production change. To repeat on `ab57dfbc`,
apply the changes from `bf3064d7` and `f2a25213` together.
The latter also gates Poor, leaving Good and Moderate unchanged.

- Executable SHA-256 `60329a6e334e057a162ec57c5f1eb77e4d2ec20654ebb8a92340986415793530`.
- Manifest SHA-256 `f704a231d7b479ad1e7ff41f11e1f097d389b0bcf4e0643141c1faff8f32ed92`
  covers hashes and outcomes for 48 per-level CSVs.

Across 9,600 paired transmissions the handed arm alone decoded 47 blocks
and the acquired arm alone decoded 15. We re-read each of the 47 losses on
the same samples with all four combinations of start and CFO. Of these, 35
followed the start alone and four the CFO alone. Correcting either error
rescued three more. Five required both corrections. The 47 share 24 seed
numbers across levels, orders and channels. Their frequency depends on the
grid and cannot estimate an on-air loss rate.

With the contribution test below, 14 of the 18 Good losses had the later
path dominant on both sweeps. Their seven seeds had errors of +18.81 to
+22.88 samples. Ideal window placement alone cannot guarantee a decode.
On Moderate, eight of 29 losses had both peaks late-dominated, all on seed
51129 in UpDown, at about +48.2 samples. That one fade recurs at eight
levels. This study and the CP 96 experiment below use different seeds and
waveforms. The difference cannot isolate the effects of advance and CP length.

**Mixed locks on Moderate.** If one sweep selects the first path and the
other the echo, their spacing error mimics a frequency offset of magnitude
`(48 / 48000) × (2400 / 0.5) / 2 = 2.4 Hz`. Among the 11 mixed losses on
seven seeds, the absolute chirp CFO error was 1.78 to 2.73 Hz (median 2.33).
After LTS correction the median absolute error of the primary read against
the true dial was 0.13 Hz (maximum 0.42). With the handed start and acquired CFO all
11 decoded. With the acquired start and handed CFO all 11 still failed.
These cases give no reason for another frequency correction.

**Reopen #176** if any cell measures a shift above +0.5 dB, if a clock
tracker or delay estimate moves the advance below 24 samples, or when
paired measurements are available for Poor, whose echo at +96 exceeds the
advance. A bound spanning the budget calls for refinement before a decision.

**Earlier CP 96 experiment at zero advance.** On ITU Good, rung 13
wideband, the acquired 50% FER point was
0.763 dB above the handed one in UpDown and 0.777 dB in DownUp. The one-sided
95% paired bootstrap upper bounds were 1.132 and 1.190 dB (target 0.5). This is
a three-level smoke test. At 27 dB PEP the handed arm decoded 109/200 and each
acquired arm 97/200. Each order had 13 handed-only and one acquired-only.
Re-read those *same* recordings with the four combinations of start and CFO.
All 28 verdicts followed the start, whichever CFO was used. The orders share
fades. These are 28 comparisons on 15 seeds.

**Reproduction.** Windows Release, `sync_cost` on `849be4a1` with TX from
`48c357fe`. The split trial build `ba5f9911` reproduced all outcome fields
for these 15 seeds in both orders at 27 dB.
Run both orders with `--rung 13 --fading good --seed 2001 --frames 200`,
`--dial-hz 7.3 --clock-ppm 0 --tx-clip 2.1,4`, wide at 22, 27, 32 dB PEP and
narrow at 13, 18, 23.
The attribution below uses the middle level of each. No truth enters acquisition.

**Which path contributed at the chosen peak?** Good has taps at 0 and L = 24 samples.
For each seed, after each `sim::Path::step`, take its complex responses A at DC
and B at fs/(2L). The two gains are (A+B)/2 and (A−B)/2 including normalization.
Multiply each by its own delayed analytic sample and the common dial phasor.
At unit peak the real sum agreed with the simulated path output within `1e-6`.
For each sweep and tap record two different powers.

1. P is mean squared gain over that tap's sweep, shifting the limits by its delay.
2. C is squared correlation magnitude of that tap alone, through the detector's
   band filter and template, at the **selected** integer lag. Recover that lag from
   the fractional detected start plus the sweep's nominal offset and ∓fs times
   detected CFO divided by sweep rate (minus for up), rounded to nearest sample.
   F or L denotes which contribution was larger, first or late, in transmission order.
   The actual correlation adds complex amplitudes. The two C values do not add to
   its power. Dominance describes a selected peak. It cannot prove resolution.

| Geometry, order | Larger P, FF / mixed / LL | Larger C, FF / mixed / LL | C both late when P both late | C both late otherwise |
| --- | ---: | ---: | ---: | ---: |
| Wide UpDown | 92 / 8 / 100 | 136 / 19 / 45 | 45/100 | 0/100 |
| Wide DownUp | 92 / 8 / 100 | 137 / 14 / 49 | 48/100 | 1/100 |
| 500 Hz UpDown | 83 / 30 / 87 | 84 / 37 / 79 | 78/87 | 1/113 |
| 500 Hz DownUp | 83 / 30 / 87 | 84 / 33 / 83 | 80/87 | 3/113 |

The 26 wideband losses split as follows. Here C also agreed on each sweep
with the nearer of 0 and 24 after the true dial shift was removed.

| C | UpDown seeds | DownUp seeds | Start error, samples | P both late |
| --- | --- | --- | ---: | ---: |
| LL | 2025, 2041, 2045, 2063, 2097, 2153 | 2025, 2041, 2045, 2097, 2107, 2130, 2153, 2162 | +18.03 to +23.23 | 13/14 |
| Mixed | 2081, 2087, 2102, 2130, 2162 | 2081, 2087, 2102 | +10.50 to +16.69 | 4/8 |
| FF | 2137, 2157 | 2137, 2157 | +1.75 to +5.07 | 2/4 |

Only the 14 LL losses are clear targets for replacing a late lock. The eight mixed
cases need evidence for the same arrival on both sweeps. In seed 2102 UpDown
the two peak errors were +22.36 and +1.78. Their midpoint does not locate a
third tap. Even with the first contribution dominant, the four FF losses remain
a window-margin problem. Both wins were seed 2099, about 1.4 samples early.
For a CP of C samples and delay span D the clean start error at zero advance
is in [D−C, 0]. At the wideband design delay D = C = 96 there is no slack.
Good leaves 72 early samples but still no late slack. Neither moving the window
nor lengthening the CP follows from these observations alone.

**Evidence capture.** The optional third argument to `ChirpDetector` is a
span of caller-owned `ChirpEvidence` slots that outlive the detector. The
two-argument constructor keeps no history. The correlator can supply both
complex outputs before normalization at the same position as its statistic.
On winning a pair, copy the up and down outputs at offsets −240 to +240
about their respective integer peaks, in increasing lag order. Centre index
240 is the selected local maximum before fractional interpolation. Preserve
the reported detection alongside the samples. Within a direction a cluster's
peak position identifies it uniquely because the tracker closes disjoint
clusters. Opposite sweeps can have the same position.

The ring is allocated once at construction. Its length is the maximum
decision delay in statistic positions, `reportLag() − correlator.lag()`,
plus both margins and the centre. Two complex floats per lag cost 1009152
bytes wide or 2327936 at 500 Hz. Capture adds one ring write per sample
and at most 962 complex copies per winning pair, including in `finish()`.
A long push can wrap the ring after the decision without losing a snapshot.
A full output span or missing history increments `droppedCaptures()` and
leaves the ordinary detection intact. Read `captured()` on the same thread
and consume or copy before `clearCapture()`, which resets both counts and
keeps live history. No arrival decision or clock correction runs here.

`test_chirp_capture.cpp` compares reported fields bit for bit and checks
each saved complex lag against a separate unwrapped recording. It exercises
both orders and geometries, coincident opposite sweeps, buffer exhaustion,
clearing between sweeps and a pair reported at end of stream.

**Scope.** Preserve acquisition, order, strength, raw CFO, report lag and
the chirp meter's coordinate. The tracker already takes the earliest *qualified
local maximum* in each sweep. A weak arrival can fail that test or share a lobe.
Once a pair wins, try a separate timing correction for OFDM on the decode
thread. Never repeat acquisition on a refusal or search on the audio callback.

**Protect the FFT window first.** Work in receive samples. Let C be the CP,
τ the fitted span from first to last path and e the old window start relative
to the fitted first arrival, including the existing advance. Moving d samples
earlier is clean under that fit exactly when `τ − C ≤ e − d ≤ 0`. The last
path must have entered the CP and the first must still be in the symbol.
Require both this interval and a hard cap of C−τ on the size of the move.

```
max(0, e) ≤ d ≤ min(C − τ, e + C − τ)
```

Use the intersection over credible fits. Abstain on an empty interval or
an uncertified move, including after rounding. A correctly timed single path
at zero advance tolerates a false early move up to C. With 48 samples of
advance it tolerates only C−48. This protects the window under the assumed
timing and span. A wrong first arrival, a missed later path or a clock error
can still defeat it. With 96 samples of span and CP there is no room to move.

Require separation of at least one resolution cell, fs/B samples for swept
bandwidth B. This is the first zero of the ideal compressed pulse. Good's
24 samples exceed the wide cell of 20 but fall below the narrow cell of 96.
An accurate fit on narrow Good therefore abstains. Test false resolutions too.

**Pair the same physical path.** Remove the nominal spacing from the second
sweep's lag, accounting for known clock stretch once. For sweep rate k in Hz/s,
a path at delay t and offset f has up and down lags approximately
`u = t − fs f/k` and `v = t + fs f/k`. Recover t from their midpoint and f
from `(v−u) k/(2 fs)`. Retain the cold-clock residual when the ratio is unknown.
Doppler changing between sweeps adds `fs (f_down−f_up)/(2k)` to the midpoint.

For two paths of separation h and differential Doppler p in lag samples,
the later path's offsets from the earlier are h−p on up and h+p on down.
Anchor on the two winning lags. Try all four assignments of those lags to
the two paths. In a mixed assignment reconstruct the missing early peak on
one sweep and the missing late peak on the other **before** taking either
midpoint. Permit independent complex gains on each sweep. Require the same
early arrival on both. Abstain on a fade, ambiguous assignments, ill-conditioned
fit or an offset difference outside the design spread. Do not use the mixed
winner's biased CFO to reject both paths.

**Fit and cost.** Save the complex correlations before normalization. These
are the inner products for shifted templates. The lag approximation is exact
only for the phase of a linear sweep away from its ends. Precompute the finite
ramped and filtered responses and Gram matrices per geometry. In white noise
the covariance between matched outputs is the autocorrelation of the effective
template at the lag difference. Include the analytic band filter in that noise
operator, and distinguish it from the response to the transmitted waveform.
Use the supported noise subspace and a fixed rank cutoff. Precompute the
double-precision factors offline. No per-pair factorization of audio samples.

Project out the later path before judging the earlier one. For two normalized
columns of inner product μ, projection leaves a fraction 1−|μ|² of early
power and cancels an exactly modelled later path including its sidelobes.
For a rectangular sweep `|μ| ≈ |sinc(B h/fs)|`, with sinc(x) = sin(πx)/(πx).
On Good the ideal values are 0.156 wide and 0.900 narrow, noise penalties of
1.025 and 5.28 in power. Use the actual Gram matrix in the experiment.
Broadening the main lobe by tapering could impair separation.

A bounded implementation to benchmark uses this arithmetic budget per winner.

- Sample h from one cell to C inclusive and p over ±fs/k samples (1 Hz,
  Poor's spread). Use quarter-cell spacing or finer, including both endpoints.
  With equal intervals rounded up in count this gives at most 17 × 5 wide or
  5 × 9 narrow. Four assignments give K = 340 or 180 coarse hypotheses.
  This is a design search range. Gaussian Doppler has no hard edge.
- Screen both sweeps by two-column projection with stored coefficients.
  Budget 128 real operations per hypothesis. A complex multiply-add takes
  eight, so four such products and two squared magnitudes per sweep fit.
  Keep up to four distinct fits for fractional refinement and validation.
  Abstain on unresolved contenders. A coarse cell alone cannot certify timing.
- Cap refinement at eight evaluations per fit. For each sweep use eight complex
  lag samples, 16 real coordinates. A precomputed 16 by 16 whitening transform
  and eight real projections cost at most 768 real operations per sweep
  (24 dot products of length 16, two operations per term).
  Allow 2048 real operations per evaluation including residual sums and
  comparisons with tabulated thresholds. Thus the proposed inner loops cost
  at most `340 × 128 + 32 × 2048 = 109056` real operations per pair. This is
  a design cap. Measure actual work including indexing, selection and copying.
- A ring holding both complex float outputs from the first candidate to decision
  with two 240-sample margins costs at most
  `16 × (reportLag() − correlator.lag() + 481)` bytes per geometry. Bound table
  and queue storage separately. Abstain on unavailable lags, queue overflow,
  exhausted search or unsupported fits. Measure worst work per push and pair.

**False splits.** Target α = 0.01 per detected pair. Keep the existing sweep threshold
of one per hour. Only noise-only exposure uses hours.

- For a fixed lag set, whiten the real observations. A fixed one-path response
  of arbitrary complex gain plus Gaussian noise of unknown scale gives the
  null subspace of rank r. Add q independent dimensions for the other path.
  With N supported coordinates and residual powers R0 and R1 before and after,
  `((R0−R1)/q) / (R1/(N−r−q))` has a central F law with q and N−r−q degrees
  of freedom under that null. Use orthogonal projections. Abstain on silence,
  zero rank gain, insufficient residual dimension or a singular noise estimate.
- Require evidence against either path alone on each sweep. Taking the largest
  tail probability needs no independence. For H predeclared alternatives within
  a pair require a tail at most α/H. Count *all* possible refinements of each
  coarse hypothesis in H, including fractional and clock variants, even if
  screened out. For fixed valid tests the union bound gives α. Neither fitting
  nuisance parameters nor conditioning on a winner from these same samples is
  covered automatically. Calibrate the entire selection on independent data
  and verify on fresh detections before claiming a conditional rate.
- High-SNR model mismatch is the main risk. Time variation within a one-second
  sweep (Moderate 0.5 Hz, Poor 1 Hz), filter error and clock stretch can leave
  signal-scaled residuals. If the extra column explains that residual down to
  noise, rejection tends to certainty. If both residuals scale, the ratio can
  instead saturate above threshold. Neither is controlled by α. Keep the cap
  and resolution floor even with very strong statistical evidence.

**Decision experiment.** Freeze the search and thresholds before held-out
runs. For single-path controls report false corrections per winning pair and
per true chirp, misses and harmful moves separately. Include 30 and 40 dB PEP
single-path fading at both Moderate and Poor Doppler spreads, both orders and
geometries. With zero events in n independent trials the exact one-sided 95%
upper probability is `1 − 0.05^(1/n)`. At least 299 such trials are needed
for 1%. Measure noise-only false corrections per hour separately.

Exercise fractional offsets, the full dial range, ±200 ppm, deep fades,
stronger echoes, path swaps, narrow filtering and tones. Remove the cap and
the separation guard in separate mutants. Plant high-SNR false fits at the
boundaries and require each mutant to expose the corresponding false move.
Report their natural rates too. Paired AWGN and robust replays must preserve
detections, order, CFO, meter, deadlines and decoded blocks.

On Good, Moderate and Poor record both raw and corrected signed first-path
error, quantiles, CP overruns, rejected corrections and both paths' sweep
powers. Include every transmission, with misses separate. Repeat the wideband
rung 13 paired sweep through the crossing on fresh seeds with the integrated
TX and RX. Use at least 200 frames per level, refine around 50%, preserve
unbracketed bootstrap draws and require the one-sided 95% shift bound at or
below +0.5 dB on Good, Moderate and Poor. Report the handed 10% FER point.
If late errors on the first path still dominate, compare fixed advance and
longer CP separately on the same profiles, accounting for airtime. No change
to either is part of this proposal.

### Other open items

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
independence of level; the two thresholds from the noise law (each sweep's crossing rate times the
window 0.01, the pair's false chirps 0.01 an hour, 11.26 / 31.88 wide and 11.87 / 30.57 at
500 Hz); in four minutes of noise, each sweep's clusters at 8 and at its threshold no more than
Rice's rate allows (and at 8 not under half of it), pairs at loose thresholds (7 / 19) no more than
the pair law allows and not under a quarter of it, and none at the production thresholds; a
chirp whose second sweep sits 11.7 dB under its first at -8 dB (S * TB about 16) found in place on
at least 32 of 40 (36 measured; 21 when each sweep had to reach 16 alone); timing and CFO across
+-100 Hz; every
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

# sync

## Purpose

Find frames in the received audio and measure what the sender's clock and dial did to them:
chirp detection, LTS/structure acquisition (M4), `CfoTracker` and `ClockTracker`. It never
decodes bits. M2 builds the dual chirp.

## Interface (M2)

- `sync/chirp.hpp`: `ChirpGeometry {low_hz, high_hz, sweep_s, gap_s, ramp_s,
  lock_spread_samples}` (the last the geometry's measured lock error on fading, Chirp lock error
  below: 27 samples wideband, 47 at 500 Hz; rx's read spans and frame_probe take three of it); `kWideChirp`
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
  session's tracker and times the members, docs/design/rx.md, Drift). `ratioSpan()`: how far the
  true ratio may lie from `ratio()`, the slope's 0.27 % interval about its mean measured from
  wherever `ratio()` stands (1 while the slope is not significant), never past
  `kMaxPlausibleSlope` (500 ppm), all of it while the model has no interval: the drift a read
  that searches it searches (rx.md, The robust receiver).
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
- **Threshold and exposure.** With noise bandwidth B the threshold is still
  `u = ln(3600 B / F)` on S × TB. F = 1 sets 16.004 wide and 14.547 at
  500 Hz. It is a nominal sweep setting. The operational noise budget is
  at most one false **pair** per hour per geometry. A lone sweep can compete
  for a partner but emits no chirp (a loud one at 500 Hz paired with its own
  cross-response until the rule below). Count clusters in each direction too.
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
  arrival on fading split in two and the half holding the strongest path paired on its own
  (M: 20, 35 and 58 extra detections in 200 chirps at 20 dB on Good, Moderate and Poor; now
  0, 2 and 11; Fading, below). The span still ends three spreads after the first sample: a skirt
  longer than a spread ahead of the earliest path is no path's, and the bound keeps a cluster
  finite while ever-stronger paths keep moving its earliest.
- **Pieces of one arrival are one sweep.** The span can end while a strong path's skirt is still
  above the threshold, and what follows opens a cluster of its own. In a 500 Hz call at 8 dB on
  Poor both sweeps were cut so: a second chirp came 491 samples after the first, both were read,
  and the second answer was keyed over the sender. Clusters with less than a spread of quiet
  between them now carry one arrival number, pairs compete for arrivals, and a cluster that only
  falls or only rises is no sweep. A pair waits as long
  for the rivals of its arrival's last piece as for its first's, but never past its report
  deadline: there the strongest known pair wins, as under a report bound. Measured, ITU Poor at 500 Hz, 4,000 chirps a point (seeds
  880000 on, 7.3 Hz): reported twice, before, 5 at 8 dB and 6 at 25 dB (0 and 1 under the short
  call's report bound), now none; as many found. On 300 chirps a point, -16 to 20 dB, every
  channel, both geometries, nothing else changed.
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
  the spread after its second sweep (in pieces, after its last piece; the report deadline can come
  sooner, Pieces of one arrival). Of pairs sharing a sweep the stronger (the weaker of its two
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
  is pending when a recording ends. A caller that must hear a chirp sooner (a reply that starts
  within the answer-lateness bound after a short call ends) gives the detector a `max_report_lag`:
  the matched filters then take the shortest FFT blocks it needs, and
  `ChirpDetector::reportLagWithin` says beforehand what lag that gives, or that the bound comes
  before a pair's second sweep is known (wide 2.74 -> 2.05 s at 32,768 points, narrow 5.82 -> 4.45 s at 65,536; the
  shortest each sweep's taps hold, for 2.2 times the matched filters' work per sample). The chirps
  found are the same to the filters' rounding: the statistic's rounding floor follows the FFT's
  length and the blocks it spans, by its derivation, and moves only beside digital silence.
  A 500 Hz short call sets 165,933 samples (its signature and the analytic allowance), 47,844 under
  what every rival takes. There a pair is decided at the bound, on the rivals known by then. The
  rival it can miss is the pair its second sweep would begin, so a stray sweep one spacing before a
  chirp, within the pair window (19,467 samples each way), can take the chirp's first sweep. Noise
  makes 2.7 to 2.8 sweeps an hour in a direction (Longer control), so that is 1 chirp in about 1,600, and a
  retry recovers it. The cross-response tests' cut 500 Hz chirps pass under this bound too. The
  bound can also come before a sweep whose cross-response the pair ends in (below).
- **The bound holds only where a frame needs it.** In a call it cost more than a retry: the false
  pair starts a spacing early, so its burst ends early, and the station keyed its ACK over the
  sender's last second (10 of 1,080 whole calls at 500 Hz, all long ones on fading). The receiver
  holds its detector to the bound (`holdToBound`) only under an expectation that allows a frame
  ending before every rival is known, 213,777 samples after the chirp's start on the short blocks.
  That is a short call's: its signatures end at 162,944 samples, its frames 3 and 4 at 171,136 or
  203,904. A call's shortest frame ends at 302,208, so there the wait delays no decode; only the
  verdict that no chirp came is a second later. Wide, every rival is known within the bound. A start decided under one
  bound stays decided when the next is set, and one whose new deadline has already passed keeps
  the lag it had (`ReportSchedule`).
- **A cross-response is no sweep.** An up sweep read with the down template (or the reverse)
  correlates where their frequencies cross: the product of the two turns at pi (s / L_c)^2, L_c =
  fs / sqrt(2k) the coherent length (490 samples wide, 1518 at 500 Hz). Content of amplitude a in
  a window correlates with the opposite template to at most a^2 K L_c^2, however long it is: K =
  1.8014 (`kCornuChord`), the Cornu spiral's longest chord squared. In a sweep's middle that is a
  few units of S * TB against its window's energy; at an edge facing an otherwise empty window (a
  band end, or a cut: a fade, a hard cut, a VOX radio's attack) the window holds that content
  alone and S * TB reaches TB K L_c / E_t: 47 wide, 33 at 500 Hz, over thresholds of 16.0 and
  14.5. Measured, noiseless: a lone full sweep's band ends give 17.9 wide and 18.9 at 500 Hz,
  N - 1169 and N - 2690 samples from it (the ramps lower the band end, not under the threshold);
  a fragment 1.6-2 L_c long gives up to 26.6 and 21.6. Before, a wide sweep cut to 5-25 % gave
  a pair of two such responses about 22,800 samples off, in the other order; at 500 Hz the pair
  window (19,467) holds a lone sweep's own response (-39 Hz apparent CFO), so a lone sweep was a
  chirp, and a cut one gave up to three. A fragment under about L_c (1 % kept) tells no direction:
  its own statistic and its cross-response are alike, and both under the threshold.

  The rule (`SweepLeakage`, `sweep_leakage.hpp`): a sweep Y within one sweep plus the CFO's shift
  (100 fs / k) and a spread of a stronger sweep X of the other direction is X's cross-response
  when Y's window holds content where the two frequencies cross, and no more than X's content in
  Y's window can give with the noise,
  S_Y <= (sqrt(R eta) + sqrt(z^2 (1 - rho)))^2. R = TB K L_c / E_t; eta is the most energy two
  neighbouring blocks of X's content hold, over Y's window energy (blocks of N / floor(N / L_c)
  samples, at least L_c: two of them hold L_c of any content at least that long and all of a
  shorter one, so the bound assumes nothing of the content's length); rho is all of X's content's
  share; z^2 = -ln 1e-4, the power past which the noise adds with `kFalsePathProbability`, as in
  `pathLevel`. X's content is found by energy: blocks of Y's window, and of X's window moved by up
  to its shift, above the window's median by what band noise reaches with that probability
  (Chernoff on a chi-square of 2 B L / fs degrees of freedom: 2.3 times at 500 Hz, 2.1 wide), in
  runs that touch X's own window. At low SNR no block is above the noise, the bound is z^2, under
  the threshold, and the rule refuses no sweep. Equal sweeps never explain each other. A sweep explained is dropped with
  any pair it is in. The later of X and Y closes before a pair with Y is due (N + shift + 3
  spreads < spacing + window + 2 spreads: the gap is longer than a spread), so `reportLag()` is
  unchanged. A report bound can come sooner (Codex): the 500 Hz short call's leaves X unknown when
  its window starts 43,651 samples or more after Y's. There Y is refused when the same bound holds
  with everything loud in the part of Y's window such an X could reach counted as X's
  (`mayBeOfLater`; which of it is X's is not known, so the most that any share of it gives). A sweep heard for more than about a tenth of its length is far over it. Before,
  two 500 Hz sweeps of one direction 96,000 to 104,000 samples apart gave a chirp in 335 of 396
  runs, 0 to 60 dB, now in none. No frame of ours holds two such sweeps. Digital silence holds the arithmetic's error of the loudest block near it (the
  correlator's rounding share), never 0. Time before the stream's first sample is silence: a check
  of sweeps timed before it reads nothing there (47fcdb98's crossing read cast a negative time to
  a ring index and read later energy; found in review).

  Where the frequencies cross (`contentAtCrossing`): X's received frequency at instant t is set by
  its matched peak alone, f_lo + (t - p_X) k / fs for an up sweep, whatever the CFO (a CFO moves
  the peak exactly as far as it moves the frequency); Y's template is at f_hi - (t - p_Y) k / fs.
  They meet at t* = (p_X + p_Y + N) / 2, and a cross-response peaks where t* falls inside X's
  content: content s coherent lengths from t* gives only the Fresnel integral's tail, 1 / (pi s)
  of it at most. A genuine pair's t* falls in the middle of its gap, gap / 2 = 2400 samples from
  either sweep, at any CFO. So Y must hold band energy within two spreads of t* (where the two
  timings can put it: each sweep is timed on its earliest path, up to two spreads before its
  strongest) above what noise reaches there with `kFalsePathProbability` (the same Chernoff bound
  over that stretch); then the bound decides. A genuine pair leaves that stretch 810 samples clear
  in both geometries: 2400, less a path (240), the band filter's ringing (870) and the stretch's
  own half (480). The two sweeps' timing errors move t* by half their sum, and a cut share's peak
  is broad (a 4 % share at 500 Hz, 20 Hz wide, is 2400 samples across): over the fine sweep below
  they moved a genuine pair's t* 465 samples at most (a 4 % share timed 931 late). A stretch a
  block wider each side reached the ringing and lost 4 % shares at 63-67 Hz.

  Without the crossing (51f15fdc, found in review), at 500 Hz past gap k / fs = 50 Hz of CFO a
  sweep's peak moves towards its partner by more than the gap: X's own window reached across it
  into the genuine partner, whose run then touched it and counted as X's content, and a 5 % share kept at
  50 or 70 Hz (S * TB 27.2 and 16.3, on the side of zero that keeps it in the band) was explained
  away and the chirp lost. Moving X's window to where its content is could not fix that alone:
  with the partner left out, X's own tail inside Y's window (1894 samples at 70 Hz) still allows
  about 37 by the bound, which takes the crossing to be anywhere; it lies 1.6 L_c past that tail.
  Wideband a peak never moves the gap (that takes 480 Hz).

  Measured (`test_chirp_cross_response.cpp`'s grid: both orders, a sweep keeping its first or last
  0-100 %, or the start lost through the second sweep, 100 cuts a geometry; noise seeds
  67601-67800):

  | Geometry, noise | Cuts read in the other order, before -> after | Chirp as it should be (from 5 % kept, else none), before -> after |
  | --- | ---: | ---: |
  | Wide, silence | 12 (12 reports) -> 0 | 100 -> 100 |
  | Wide, 26 dB | 12 (12) -> 0 | 100 -> 100 |
  | Wide, 14 dB | 8 (9) -> 0 | 100 -> 100 |
  | 500 Hz, silence | 28 (52) -> 0 | 88 -> 100 |
  | 500 Hz, 26 dB | 30 (54) -> 0 | 90 -> 100 |
  | 500 Hz, 14 dB | 31 (54) -> 0 | 91 -> 100 |

  Misses near the threshold are unchanged trial for trial: 200 chirps a point, CFO -100..+100 Hz
  across the seeds, both orders: wide -18 dB 154 found and -19 dB 88, 500 Hz -21 dB 136 and
  -22 dB 75, before and after, none in the wrong order or off in CFO. Noise alone, an hour a
  geometry: no chirp, before or after. Through rx (robust DBPSK frames, the chirp cut on the air
  after the transmitter, 20-40 dB, 90 frames): before, 9 frames gave a DownUp event besides their
  own, each a mark link would take for the other rung, and 265 reads; after, none and 220 reads,
  the same 70 frames decoded (`test_robust_chirp_cut.cpp`). At a 37 Hz dial offset the crossing
  leaves the band end and the old detector gave none either.

  Cost on the hot path (Release, the M4 Mac, `nice`: 600 s of noise with a chirp every 10 s, orders
  alternating, every other one's first sweep cut to 10 %, pushed a second at a time; three runs of
  each build, alternating): wide 2.720 -> 2.748 ms of CPU per pushed second on average (+1.0 %),
  p99 4.06 -> 4.10 ms (+0.9 %); 500 Hz 2.997 -> 3.034 ms (+1.2 %), p99 4.67 -> 4.73 ms (+1.3 %).
  What it adds is a store per sample into the energy ring and `explains()` when a sweep closes. The
  same stream: 59 chirps sent, 88 found wide and 151 at 500 Hz before, 59 each after.

  Large offsets, the detector before the rule / 51f15fdc / with the crossing: a 5 % share at
  either sign of 50-100 Hz and 0, 10 and 100 % at 70 Hz, both cuts, orders and geometries, 320
  captures without noise: 0 / 8 / 0 lost (51f15fdc: 500 Hz, 50 and 70 Hz). A 1 Hz sweep, 0-100 Hz,
  3-10 % kept, both cuts, orders and geometries (4848 captures): 4384 in order and 24 in the other
  / 4023 and none (385 lost, 500 Hz 3-6 % shares at 34-92 Hz) / 4408 and none, nothing lost. In
  noise (500 Hz UpDown, the tail lost, 5 % kept, 200 seeds; 26, 20 and 14 dB): at -50 Hz 184, 178
  and 167 / 3, 25 and 52 / 184, 178 and 167; at -60 and -70 Hz 181-200 / 0-1 / as before; the
  same counts as before in all 30 rows (5 and 10 %, -50 to -100 Hz). Misses near the threshold,
  noise alone and the grid are unchanged by the crossing; its cost (a sum over at most 960 ring
  samples an `explains()`) is within the runs' spread.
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

### Fading: why a robust frame's chirp is missed

SNRs are PEP over the noise in 3 kHz. **M** measured, **C** computed from a stated law, **A**
assumed.

**What a missed chirp is (M).** `robust_fer --rung 1` (16-FSK R1/4, rung 1 then), 200 frames a point, seeds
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
sweep has to reach alone and the other did not in 46 of 67 on Good, 78 of 82 on Moderate and 44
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
independent on every channel (they read audio a gap apart). The detector uses none of this: each
sweep alone has to reach 16 on its strongest path, so one faded sweep loses the chirp whatever the
other reads.

**Detector or channel (C from M).** From each frame's truth (each path's power over each sweep),
400 noise draws per frame give each rule's expected misses. The ideal detector sums both paths of
both sweeps with their delays known (a genie on the delay profile, so a bound), at a stated false
chirp rate: S * TB 38.9 at 0.01 an hour, 41.6 at 0.0009 (the rate of 16 each, by the law below).

Misses in 200 at -12 / -10 / -8 dB (the models take each path's coherent power over each sweep,
the squared mean of its gain):

| Channel | Measured, 16 each | Model, 16 each | Measured, pair test | Model, pair test | Ideal |
| --- | --- | --- | --- | --- | --- |
| Good | 27 / 8 / 5 | 27.7 / 12.8 / 5.6 | 17 / 6 / 2 | 19.8 / 8.2 / 3.2 | 13.3 / 5.3 / 1.2 |
| Moderate | 31 / 15 / 3 | 31.6 / 15.4 / 6.4 | 17 / 5 / 1 | 19.0 / 8.2 / 3.1 | 4.1 / 0.4 / 0.0 |
| Poor | 15 / 6 / 4 | 37.6 / 19.4 / 10.4 | 7 / 4 / 1 | 22.9 / 11.9 / 6.7 | 5.0 / 2.3 / 1.0 |

The model reproduces 16 each's misses on Good and Moderate. On Poor it overcounts them: there
a tap's phase turns within the sweep (1 Hz), which moves its compressed peak by kappa samples per Hz
more than it spreads it, so the coherent power understates what the peak search finds (with each
path's full mean power instead 16 each's model gives 13.4 at -12 dB against 15 measured).
The gap is the detector's, in two parts. Each sweep must reach 16 alone: the pair test below
closes that part (on Good and Moderate its model and its measurement agree within 3 frames).
Each sweep is timed on one path where the ideal sums both: open, and largest on Moderate, whose
two paths fade apart (4 misses ideal, 17 with the pair test at -12 dB).

**The pair test (M, C; not in: branch `v2-sync-chirp-pair-rule`).** Noise crosses a level u in one
sweep's statistic at Rice's rate B sqrt(pi u / 3) exp(-u) per second (B the swept band), and the two
sweeps' noise is independent. So each sweep can be held only to stand above the noise in its pair
window (T_w = 2 W / fs, 94 ms wide, 811 ms at 500 Hz; probability 0.01: S * TB 11.26 wide, 11.87 at
500 Hz) and the two together to what noise reaches 0.01 times an hour (a false chirp is two
independent excursions one spacing apart: S_up + S_down >= 31.88 wide, 30.57 at 500 Hz, from F <= 2
* 3600 * T_w * (pi B^2 / 6) * exp(-c) * ((c - 2 u_t)(c + 1) + c + 2), c = max(u_p, 2 u_t)), pairs
competing on the sum. 16 each sits at 0.0009 an hour by the same law. On the same frames, with the
tracker below: missed chirps 67 -> 38 on Good, 82 -> 42 on Moderate, 44 -> 19 on Poor, AWGN none
either way; decoded at -12 / -11 / -10 dB 77 / 115 / 145 -> 81 / 119 / 146 on Good, 58 / 129 / 175
-> 64 / 137 / 185 on Moderate, 38 / 133 / 186 -> 40 / 138 / 188 on Poor; 10 % FER -8.16 -> -8.37,
-9.75 -> -10.18, -10.20 -> -10.28 dB; every miss left still cause 1. Noise alone: no false chirp in
30 hours per geometry.

It is not in because the noise law does not price the station's own audio. 16-FSK's statistic has
the noise's mean (1.0 to 1.3 over each 0.25 s of a 16-FSK burst at 10 dB) but not its tail: its
largest value per 0.25 s is 10 to 22, against 5 to 9 for noise and for DQPSK. With each sweep
needing only 11.26, those peaks pair: in `test_receiver_marks.cpp`'s scenario (a DQPSK burst, then
a 16-FSK burst whose second member rx does not read, 10 dB, seeds 1-40) 41 events beyond the
frames', against 1 with 16 each, one of them a false UpDown mark read as a three-member burst
(the scenario's test fails on its seed 6). The detector alone on back-to-back 16-FSK R1/4 payloads
without chirps at 20 dB: 58 -> 203 false chirps per 100 payloads; on tone ACKs 27 -> 77 per 100
(rx holds the channel through a frame it decodes, so a station sees these only where it does not
read the audio). Two guards were tried and measured: each lag
divided by the mean of the 0.5 s before it (never under 1) left 105 per 100 16-FSK frames at
10 dB (151 without it, 42 with 16 each); and the sweep's coherence over K segments of the
template, G = |sum c_k|^2 / sum |c_k|^2 (K for a chirp, 1 for energy in one segment), read 2.5
to 4.2 of 8 on the false sweeps, 7.96 on a strong chirp, about 5 expected for a chirp at the weak
sweep's level with its noise: no separation where it is needed.

**The arrival tracker (M, in).** Arrivals, above: the span counts from the earliest path. Against the
detector before it, on the same audio:

- Dual chirps alone (`sim::Path`, 200 a point, both orders, 7.3 Hz, seeds 56601-56800, wide and
  500 Hz, AWGN, Good, Moderate and Poor, -18 to 20 dB): every chirp found before is found, at the
  same start and CFO (rms, 95th percentile and maximum equal to the printed digit), with no wrong
  order. Extra detections at 500 Hz at 20 dB went 20 -> 0 on Good, 35 -> 2 on Moderate and
  58 -> 11 on Poor, and 12 -> 0 on Poor at 0 dB. Wide had none before or after.
- OFDM's chirp (`sync_cost --rung 4`, QPSK R1/4, 200 frames, -3 / 0 / 5 / 20 dB, Good and Poor,
  both geometries): every frame decoded as before, acquired and handed. At 500 Hz on Poor, false
  events went 2 -> 0, 7 -> 1, 25 -> 3 and 41 -> 11, of which companions were 34 -> 3 at 20 dB
  and reversed or 33-43 Hz placements 22 and 16 -> 2 and 2. On Good at 20 dB they went 2 -> 0.
  Wide is identical.
- `test_receiver_marks.cpp`'s scenario (40 seeds, 10 dB): 1 extra event, as before. The detector
  alone on 16-FSK payloads and tone ACKs: the same false chirps as before.
- Noise alone (`sync_cost --noise-seconds 108000`, seeds 56601 wide and 56602 at 500 Hz): no
  pair in 30 hours. Clusters at the threshold were 2.8 and 3.2 an hour wide, 3.2 and 3.1 at
  500 Hz. A cluster can only last longer than before, so its count only falls.
- `robust_fer`, the frames above (Good, Moderate, Poor -12 to -4 dB, AWGN -14 to -10): every
  row identical, misses included.

**What would close it (C).** The pair test, once the station's own waveforms are priced as the
noise is: the tail law of the statistic over 16-FSK and tone ACKs (the family the station
transmits), or, in a session, the peer's CFO known to a few Hz, which narrows the pair window,
and every false-pair rate with it, by the ratio of the CFO ranges (100 Hz to a few). Then the
gap to the ideal: summing a cluster's paths, which needs the noise law of a sum over the
cluster's lags. A sweep faded into the noise is beyond any two-sweep rule: on Moderate seed 56611
the down sweep's paths sat 19 and 16 dB under the mean and read S * TB 3.6 to 7.6 from -9 to
-4 dB while the up sweep read 92 to 229; such a frame needs one sweep and a known CFO.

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

### Drift inside a burst (`BurstLine`)

An OFDM burst teaches the session's tracker nothing (only robust members are timed), so an OFDM
call's clock stays unmeasured. A wideband burst spans 14 frames, some 850k samples: 100 ppm moves
its last member 80 samples, where Poor's window has 8 to spare early and 24 late.

- Each frame's own LTS pair is heard before the frame is read. On an unmeasured clock rx takes its
  first arrival (`LtsPlacement`) and adds it to one line for the burst, offset = c + s * nominal,
  and reads the frame at the line. Every arrival so far, the frame's own included, is weighed again
  at each frame: the least cost a bounded search finds, each arrival's squared misfit over 6 samples
  (`kArrivalSigma`) capped at 3 sigmas, s from 0 +- 100 ppm (`kSlopeSigma`), c from 0 +- the
  window's advance.
- No frame is re-timed on its own arrival alone, which lost about half the bursts on fading (SPEC).
  The first arrivals pull the most, as they must to find a drift; one that heard only the later
  path pulls at most its own frame and the next, since the cap leaves it out once the others agree.
  A running filter with a gate, the first version, could take one wrong early arrival for the drift
  and then refuse every right one (Codex on f808f3b6).
- Only where frames are read moves. The events' start, ends and clock ratio stay nominal: they are
  the answer's time reference. A slow sender's last member ends later than its
  nominal end by the drift, and its event with it: the answer's guard covers it (engine.md).
- A significant tracker (a call that ran robust bursts) sets the ratio itself; no line then.
- **Measured** on whole calls, 24 KB at 20 dB PEP, 7.3 Hz (`transfer_sweep --arm commands --rung
  auto`) at f808f3b6, the line's first version (the present one gave 50 paired calls the same,
  call for call), the same calls with and without the line, all delivered:

  | Channel | Clock, ppm | Seeds | File bytes/s, nominal places / the line | Call time |
  | --- | --- | --- | --- | --- |
  | Poor | 100 | 120201-120220 | 200 / 246 | -18.5 % (se 2.6) |
  | Poor | -100 | 80691-80700 | 234 / 265 | -11.6 % (se 4.4) |
  | Poor | -200 | 80681-80690 | 184 / 238 | -23.2 % (se 4.5) |
  | Poor | 0 | 120201-120220 | 252 / 254 | -0.7 % (se 0.6) |
  | Good | 100 | 120221-120230 | 261 / 262 | -0.6 % (se 0.8) |

- **Known limit.** A descriptor whose first arrival is false and early moves the whole burst. The
  members can outvote it, from the third or fourth on when they agree; how soon depends on their
  offsets and on the arrivals the search finds. A sender 200 ppm slow can drift out of the search
  first, and the burst is lost. Left to
  do: search again around the chirp's own place after misses in a row.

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
A fitted intercept absorbs a constant bias. The largest measured spread for each geometry,
rounded up, is `ChirpGeometry::lock_spread_samples`: 27 samples wideband and 47 at 500 Hz
(`frame_probe` and rx's read spans take three of it).
Doppler can move a lock outside the path-delay interval.

## Structure acquisition and the CFO tracker (S7, proposed: to agree before it is built)

A warm OFDM burst may drop its dual chirp (1.2 s wideband, 2.2 s at 500 Hz; link.md, The anchor).
The receiver then finds the burst from its own structure: the descriptor's LTS pair, two identical
symbols at a time the receiver can bound, read at a CFO it already holds. Two pieces, both sync's:
the search (`LtsSearch`) and the CFO it searches and reads at (`CfoTracker`). rx runs both
(rx.md, OFDM bursts without the anchor); tx, link and the engine decide when the anchor goes
(link.md).

**Where it looks.** A reply starts on the air in `[h, h + L]` (SPEC, Answer timing: h is the
receiver's ACK end plus its deaf-after plus G, L = 1.5 s). A chirpless burst's descriptor takes the
chirp's place in that rule (tx). The search runs only inside that window, widened by the clock
ratio's span and the analytic filter's delay, never free-running: its false candidates are counted
per reply window, not per second of audio.

**The statistic (level-free).** For each start `t`, each LTS symbol's body (the FFT span after its
CP: 1024 samples wideband, 2048 at 500 Hz), moved down by the tracker's CFO, is projected onto the
LTS's own N carrier bins (`X_k`, a sliding DFT of those bins, computed afresh every 1024 starts so
rounding never accumulates), and matched against the LTS cells `L_k` over the bins' own energy:

    rho_i^2(t) = |sum_k X_k conj(L_k)|^2 / (N * sum_k |X_k|^2)

Numerator and denominator live in the same N-dimensional space (Codex on #357: a correlation over
the finite body against a band-masked energy is no projection, and an interferer just outside the
mask could count in one and not the other). So the level cancels (INV-RX-LEVEL-001), anything
outside the bins counts in neither, and white noise gives exactly Beta(1, N - 1), N the carriers
(59 wideband, 21 at 500 Hz): `P(rho^2 > x) = (1 - x)^(N - 1)`. One path at per-carrier SNR g gives
`rho^2 ~ g / (1 + g)`. The two symbols add without phase: `Lambda(t) = rho_0^2(t) + rho_1^2(t)`,
so the pair needs no phase coherence and a CFO error `d` costs only `sinc^2(d T_body)`: 4 % at
5 Hz, 14 % at 10 Hz wideband. The two bodies do not overlap, so under noise they are independent
and the pair's tail is the convolution of the two Beta laws, computed once per geometry. A body
with no nonzero sample (the station's own key-down zeros, SPEC Own transmission) reads 0.

**Threshold and the picker.** Every start in the window is scanned (stride one sample). An origin
is placed by a peak up to the design delay D after it (below), so the peaks that can place an origin
in a window of W starts run D past its end. The threshold puts the false candidates at 10^-3 per
reply window by a union bound over those W + D peak times (Codex on #357: no independence between
neighbouring starts is assumed): with W = 2 G + L + R + 1 = 86,305 (R the path's round trip,
`link::replyWindowStarts`) and D = 96, a start's tail is 10^-3 / 86,401 and the threshold 0.32908
wideband, 0.79754 at 500 Hz (computed once per process for each geometry and width; the S7 cost
and placement studies ran at 72,961 starts, 0.32665 and 0.79248, before R was counted). The starts
above it form clusters (runs merged across gaps up to the design delay);
a cluster's peak is its strongest start. A start one symbol early or late matches one of the two
LTS symbols and reads about half the true start, so a cluster with a stronger one within a symbol
plus the design delay is that ghost and is dropped. That rule is argued for clusters an LTS pair
makes; for an arbitrary interferer's runs it is plausible, not proven (Codex on #357), and the null
study's interferer scenes measure it.

**Block by block** (`LtsWindowScan`). The receiver's history arrives a block at a time. Each call
re-reads two pairs before the last peak it decided and keeps only the peaks after it
(`LtsFind::peaks_through`), so a cluster or its ghost across a boundary is judged whole and
reported once. A reported peak can precede its cluster maximum by up to 17 samples wideband
or 97 at 500 Hz (below), so its verdict waits those extra samples beyond the usual ghost
neighbourhood. A window is complete only once its peaks are decided through `to + D`: until then
an origin at its end can still be placed by a later, stronger path (Codex on #357: a two-path
descriptor whose peak lay past the window's end was lost between 1024-sample blocks). A window
ended early (a new expectation) keeps the candidates `beforeCut` keeps (`endBefore`; the earliest
cut holds). A cut is a logical boundary, not proof of another transmitter, so a resolved origin
before it stays however far past it its strongest path lies; only the window's end standing in for a
faded first path is vetoed once the raw maximum reaches the cut. Moving the reported peak before
the cut must never move a new burst into the old call.
Pending and future candidates apply the same rule (Codex on 93b65985). A cut shortens the scan
but leaves the original last start in force for peak placement. A retained candidate
whose origin lies in the window is charged one descriptor read; the descriptor's CRC under the
call's key refuses a false one.

**The origin: first arrival, not the strongest path.** On Poor the strongest path can be the
second, 96 samples late, which a CP of 128 opened 24 early cannot hold. D bounds the paths'
physical separation. Their measured maxima can be farther apart. The two delayed carrier sums
add before squaring, so their cross term, noise and residual CFO can move either maximum. On
Poor (#357) the late maximum could lie at F + 97 with the early one at F.

The **raw maximum** P of each cluster decides ghost comparisons and the `beforeCut` veto
for a window-end stand-in (`raw_peak`). On a surviving lobe take
the strongest start no later than `to + D`. If this lies before P, require the shoulder there
to pass the full window threshold and rise strictly to P, inside the first null of the occupied
carriers' cyclic response. Otherwise drop the candidate. In the D starts before that supported
peak, the earliest start above both the path threshold (the same null law over D starts) and
the strongest path's sidelobes locates a lobe. Its top places the origin. If the top is clipped
at the left edge, follow the same early lobe strictly uphill to Q and constrain the peak further
to Q + D only if that shoulder meets the same requirements. A distinct early path after the
window cannot bring an out-of-range maximum back into it.

This **reported peak** and its own statistic are `LtsCandidate::peak` and `statistic`. It
sets the final `firstArrival` lookback, window-end placement and `peaks_through`.
Every report still requires a full-threshold crossing in the original W + D starts. A lone
maximum at `to + D + 8` can now place an origin at the end if its shoulder qualifies. Such a
recording cannot distinguish a faded first path from a later transmission on timing alone.

With M = `ceil(fft_size / carriers)` (18 wideband, 98 at 500 Hz), the shift is at most M - 1.
The latest raw maximum that can contribute is `to + 113` or `to + 193` respectively. Both
scans close on reported peaks through `to + 96`, counting the extra context once. The no-read
control ends at `F - (D + M + 1)` (F - 115 or F - 195), beyond shoulder support for a maximum
centred at F. This bound is relative to the measured maximum. It cannot rule out a displaced
maximum, sidelobes or unrelated noise. Score the injected pair and other alarms separately.

A frame starting y samples past `to` with its own spread d is read y early. Its FFT opens at
`to + CP - A`, inside the usable interval `[to + y + d, to + y + CP]` iff `y <= CP - A - d`
before filter margin and clock walk. A single path (d = 0) allows 104 samples wideband
(128 - 24), 112 with a tracked clock (128 - 16), and 144 at 500 Hz (192 - 48). All cover D,
but the last 9, 1 and 49 samples of the respective raw reaches fall outside. At full spread
(d = D) only 8, 16 and 48 samples fit. A start beyond the window is already late. Spending a
CRC-guarded read there, possibly refused, avoids dropping a legal burst with a faded first path.

A peak up to D past the window's last start whose earlier path faded below that
test is placed at the last start: by the window's definition its first arrival F lies in
`[t_peak - D, to]`, and the threshold already counts those peaks. The read is exact for F = `to`
(the end-of-window case the cost trial measures). For an earlier F it lies between F and the
strongest path, never later than the peak an unresolved first path reads at anywhere in a window;
the reader's tolerance is `d - CP + A <= placed - F <= A`, `[-8, +24]` samples at d = D, CP 128 and
advance A = 24 (A = 16 on a tracked wide clock), before filter margin and clock walk, so a faded path
more than A before `to` is read late. Codex's witness (rung 13, 27 dB, first path 0.19 and 0.636
D later): windows ending at F + 0, 24, 48, 72, 90 and 96 placed the origin that far late; the
descriptor passed every time, DATA matched 2, 2, 1, 0, 0 and 0 of 2. The drop before lost them all
(Codex on 93b65985). No single placement is safe for every F in `[L, to]` once `to - L > CP - D`. Until 2026-12-18 such a peak placed its origin at itself, past the window, and was
dropped: the S7 cost rerun lost up to 47 % of the fading bursts it placed at the window's end, at any SNR. The chirp's
lock error (Chirp lock error, measured) is the bar: structure acquisition must be no worse on Good,
Moderate and Poor.

**Its cost.** A sliding DFT of the N carrier bins: N complex multiply-adds per start and symbol,
the bins computed afresh every 1024 starts, so a wideband window is about 9 million complex
multiply-adds at one CFO. The thresholds are computed once per process. Measured on the Pi beside
the chirp detector (`tools/sync_cost`).

**`CfoTracker` (one per call and direction, in rx).**
- A chirp of the call's peer (a robust frame, an anchored burst, the handshake) sets an
  uncertified prior: the chirp's reading, bounded by its phantom bound (`phantomBoundHz`).
- A burst's accepted frames certify a grid their CRC passed on, never a value no CRC tested (Codex
  on #360: frames decoded at 7.3 Hz certified 7.333; a value that followed every residual would
  walk on noise). Each frame brings its read grid `f`, its own measurement `m` (prior + r, its LTS
  residual) and that reading's sigma_r. The burst's measurement `m_hat` is the m's averaged by their
  sigma_r^-2, with sigma `s`. The value is the read grid nearest `m_hat`; the bound is
  `|f - m_hat| + 3 s`. A code tolerates some offset, so a CRC at `f` does not measure `f`, and the
  grid's distance from what the frames measured is a common offset, not noise: it stays in the
  bound however many frames passed there (Codex on #360: taken as each frame's independent error,
  a common 3 Hz offset over 14 frames certified 2.41 Hz). A prior held 3 Hz low on which every
  frame passed keeps its grid with a bound over 3 Hz, so the next burst reads at prior + r first
  (no latch); a prior 4 Hz low on which the descriptor passed and its members only at prior + r
  certifies the members' grid, never a mean between the two.
- A refused frame changes nothing (SPEC, CFO tracking). Nothing resets the value to 0: with
  nothing certified it is the last chirp's, the handshake's at worst (SPEC, CFO state).
- A structure-acquired burst is read at the tracker's value, its bound in place of the chirp's
  phantom bound. A certified value moves only on a CRC: the reader's retry at the other CFO (rx.md,
  OFDM step 5) is that hypothesis, and an accepted read at prior + r moves the tracker.
- Drift allowance: `bound(t) = |f - m_hat| + 3 s + R dt`, R a dial's drift rate. The design value is 0.05
  Hz/s (a 0.5 ppm TCXO's warm-up at 30 MHz is 15 Hz over 600 s), so 20 s between bursts adds 1 Hz,
  far inside the LTS pair's unambiguous range (+-20.8 Hz wideband, +-10.7 Hz at 500 Hz). The rig's
  own logs measure R before alpha.
- The bound has no cap: 1.5 Hz of sigma and 20 s of drift give 5.5 Hz, past the chirp's 4.8 Hz
  phantom bound (Codex on #357). The cost study measures prior errors of 0 and 4 Hz only, so its
  verdict holds only for a burst whose window opens with the tracker's bound at or under 4 Hz;
  link's anchor rule anchors any other.
- A step beyond the bound fails the burst. The sender's missing ACK puts the anchor on its next
  burst (link.md), and that chirp sets a new prior.

**Measurements before link's rule ships** (seeds 78301-78900, `docs/study/s7_structure`, protocol
registered on the PR before any run):
1. Null, recorded separately (sampling plan and falsification rule in `docs/study/s7_structure`,
   Codex on #357): per geometry, 10^5 independent white-noise windows of the production width through
   the simulated radio's receiver and rx's own analytic filter, each window with its own noise and
   filter history; the claim P(a window charges a false read) <= 10^-3 is rejected at 121 or more
   windows with one (one-sided, 2.5 % per geometry for both at 5 %; the plan's 120 had a size of
   2.82 %, corrected before any run). Raw crossings, retained peaks
   and reads are counted per window and reported with window-level intervals (never a binomial
   interval over correlated starts). Separately, and never pooled with the calibration: digital
   silence, a narrow interferer just outside the band, tone ACK trains (the 100-ACK set, 5-30 dB),
   robust frames (spread and DQPSK, 0-30 dB) and a foreign call's OFDM burst (found, then refused
   by its CRC). wire.md's candidate-rate margin is derived only from these.
2. The cost, where it matters: `sync_cost --acquire structure` reads each rung's frames found by
   this search against a perfectly placed reader on the same recordings, over the rung's own
   transition (its 50 % and 10 % FER points), on AWGN, Good, Moderate and Poor, at a prior error
   of 0 and 4 Hz (so conditional on a tracker bound of at most 4 Hz, above). The search covers the
   reply window rx would search, in rx's filter and clock coordinates, ending at the frame's first
   arrival (its latest legal start), and reads the design delay past it; the noise before the
   window is context only. A miss, a wrong lock and a decode failure are told apart per frame, so
   this subsumes the detection floor where a rung runs: link's anchor rule takes the rung chirpless
   on a channel where the 50 % point moves at most +0.5 dB (tools.md's bound) and acquisition alone
   loses at most 2 % at 48 dB. A clock offset is left out: 100 ppm moves the pair's 2304 samples by
   a quarter sample.
3. rx: bursts read structure-acquired against chirp-acquired on the same seeds and channels;
   member FER equal within the CI.
Item 1 is about 5 core-hours, item 2 about 5 on the builder; item 3 about one.

## Open

### Short chirps (measured and agreed 2026-12-20; built in sync, rx and rate, tx and session on Windows)

The user's fast connect (2026-12-20): fast down to about 0 dB, the robust path after. The short
call is already fast in its codes (rate's `shortControlCode`), but each of its four frames starts
with the 1.2 s chirp: 4.88 s of the 10.86 s setup on a 20-byte status, against 3.84 s of content
and 2.14 s of gaps (#368). The chirp's length buys detection near -19 dB on AWGN; a frame whose
sender has just heard its peer at a strong reading does not need it.

**Measured** (`chirp_probe`, the production `ChirpDetector`, 200 paired seeds 90001-90200 per
point, dial 7.3 Hz, 25 ms gaps for the short sweeps). Found of 200, then on Poor the lock's mean
and spread in samples and the CFO error rms:

| Sweep, band | AWGN -12 | Good -6 / -3 / 0 / +3 | Poor -6 / -3 / 0 / +3 | Poor at +3: mean, spread, CFO |
| --- | --- | --- | --- | --- |
| 0.5 s, 300-2700 Hz (today: 1.2 s) | 200 | 194 / 197 / 199 / 200 | 199 / 200 / 200 / 200 | 3.6, 14.4, 1.50 Hz |
| 0.25 s, 300-2700 Hz (0.55 s) | 200 | 191 / 196 / 199 / 199 | 191 / 198 / 199 / 200 | 13.9, 25.7, 4.40 Hz |
| 0.125 s, 300-2700 Hz (0.3 s) | 132 | 174 / 194 / 196 / 199 | 158 / 188 / 194 / 197 | 17.6, 32.1, 7.49 Hz |
| 0.125 s, 1200-1800 Hz (0.3 s) | 116 | 156 / 178 / 192 / 198 | 160 / 187 / 194 / 197 | 32.9, 38.6, 2.22 Hz |
| 0.0625 s, 300-2700 Hz (0.175 s) | 3 | 108 / 163 / 192 / 195 | 104 / 157 / 182 / 194 | 27.2, 39.7, 13.6 Hz |

Detection follows the sweep's energy (a quarter of it costs 6 dB), not its band: the 600 Hz sweep
keeps today's sweep rate and so its phantom (CFO 2.2 Hz rms on Poor), but locks 2.6 times wider.
At full band the CFO error grows with the sweep rate, as `phantomBoundHz` says (19.2 Hz bound at
0.125 s). False pairs: 4 in 36,000 trials, all short sweeps. Moderate falls between Good and Poor.

**Proposal.**
- A quarter-length chirp, 0.125 s sweeps over today's band: found 97-98.5 % from 0 dB on every
  fading channel (94-97 % at -3), close to today's chirp at -6. Measured with 25 ms gaps; built
  with 64 ms ones, the least that holds the channel SNR's noise reading (one 1024-sample block
  between the two 1024-sample guards, `kMinGapSamples`: the analytic filter's 434-sample tails
  and the design delay fill a 25 ms gap, and every frame behind it read NaN, Codex on
  v2-short-chirp-rx). 0.378 s instead of 1.2 s: 0.82 s less per frame.
- Only inside a call, where the sender has just heard its peer and the call's CFO is certified:
  short-call frames 2-4, robust DATA bursts and OFDM anchors. Frame 1 keeps the long chirp in the
  first slice (session.md). The short chirp's CFO reading is held to its own phantom bound and
  never replaces the session's; its timing carries the geometry's own `lock_spread_samples`
  (rounded up from the matrix's largest from -3 dB up: 36.6 on Poor, so 37).
- **The receiver names it**, as it names the next frame's code and the DATA rung: its reading is
  of that sender's signal against its own noise, on the path the next frame takes, so it is the
  SNR detection depends on (no reciprocity margin; Windows' review). The callee names frame 3's in
  the answer signature, the caller frame 4's in frame 3, the receiver's DATA ACK the next burst's;
  the caller names frame 2's in frame 1 from its stored reading of the callee, Full without one.
  Rate decides from that reading: Short when its detection at that reading costs less in expected
  retries than the 0.82 s it saves (rate.md, Short chirps; a reading's age does not enter, every
  naming site reads a frame of the same call). Every retry, timeout and RTO sends Full whatever was
  named (one session rule), and rx accepts a Full chirp anywhere.
- **Interface.** sync: `ChirpLength {Full, Short}` and `chirpOf(band, length)`, a short
  chirp on each band (500 Hz's below). tx: every robust frame, burst and OFDM anchor
  takes a `ChirpLength` (Full by default) and `robustFrameSamples` counts it. rate:
  `shortChirpPays` from the station's reading of the peer (rate.md, Short chirps). session:
  chooses it per frame, Full on
  frame 1 and on every retry; the session's timing bounds take Full for a latest end and Short for
  an earliest. wire: one bit at each naming site (both signatures, ShortConnect, ShortConnectAck,
  the ACK word), a `kWireVersion` bump. rx: both detectors on every sample, a Short chirp kept
  only under an expectation that names it (`rx::Expectation::short_chirp`); each candidate keeps
  the length that found it, and every placement, read span and closure lag takes that length's.
- **CFO in a call.** The expectation that names Short carries the CFO prior the station reads it
  at (`sync::CfoPrior`: the engine's, from the peer's last decoded frame, `FrameEvidence::cfo_hz`
  within `cfo_span_hz` grown by `kDialDriftHzPerS`). That span is the decoded frame's own, within
  the prior's bound carried to the grid the frame was read at (`boundAtGrid`): spread's half a coherent block's resolution (3.9 Hz,
  `phy::spread::kCfoReadBoundHz`), DQPSK's z^4 reading and an OFDM frame's LTS each the offset left
  in the read plus three standard errors (`certifiedBy`, the tracker's rule for one frame). So each
  frame of a run of Short bursts measures the sender anew, and the bound does not grow from burst
  to burst until rx would refuse the prior. The candidate is read at that prior and its
  bound, or at its own reading and 19.2 Hz phantom bound when that is tighter. A Short anchor
  teaches the path's tracker no chirp (it was read at the prior); its frames' CRCs still certify.
  A Short chirp found outside a naming expectation is dropped as it is found, so an idle
  station's false pairs are the Full detector's alone. Running the Short detector on every sample
  costs 0.25 % of real time on an M4 laptop (the Full one 0.27 %: 0.15 and 0.17 s per 60 s of
  audio at their default report lags) and needs no warm-up when a window opens.
- **Built in sync** (`chirp.hpp`): `ChirpLength`, `kWideShortChirp`, `kNarrowShortChirp`,
  `chirpOf(band, length)`. Each length's detector pairs nothing from the other's chirp
  (`eachChirpLengthIgnoresTheOther`), and every cut-chirp cross-response test runs on the short
  sweep too, with the cut share counted in coherent lengths: under one it gives no chirp, from 1.6
  (the 500 Hz grid's 5 %) the chirp once. The 10 ms ramp is 8 % of a short sweep (2 % wideband),
  so a cut that keeps mostly ramp is found in its order but timed where its ramp and the
  template's overlap pull it: a 9 % share 50 Hz in reads 11 samples late and 4.6 Hz off, 16 %
  1.4 samples and 0.55 Hz, 25 % 0.3 and 0.12. The in-call read at the call's CFO prior covers the
  CFO, and 11 samples is inside the short chirp's 37-sample lock spread.
- **Built in rx** (`RobustReceiver`'s `short_chirp`, `OfdmBurstReader`'s `OfdmAnchor`,
  `OfdmBurstDecoder::short_places`, `sync::ofdmBurstPlaces(..., anchor)`): the above. A new
  expectation re-reads a short chirp found but not yet read: at its prior, or dropped where it no
  longer names Short. Naming one after it was found is not supported (it was dropped); the engine
  names it when it sends the frame that names it, before any reply. Every frame's evidence says
  which chirp headed it (`FrameEvidence::chirp_length`): a request for Short may be answered by a
  Full retry.
- **The burst's place** (`LtsPlacement`, wideband). A chirp locks anywhere between the channel's
  paths: on Poor half the design delay late when its sweeps take different paths, 96 samples late
  when both take the second. The FFT window absorbs its advance, 24 samples. So an anchored burst
  waits for its descriptor's LTS pair and reads `LtsSearch`'s statistic around the chirp's place.
  The strongest path is the first arrival unless more stands out before it than after, each start
  weighed over what the strongest path's sidelobe there and the noise can make together. The
  reader moves a burst later than the advance it reads with (24 samples, 16 on a tracked clock) to
  that arrival; every other keeps the chirp's place. A place moves at most the design delay and the
  advance (`kFurthestMove`), and rx's `decidedThrough()` stays that far behind every chirp, and as
  far again as the steepest clock moves the chirp's own start (`furthestClockMove`). The
  comparison with what stands after keeps a close pair of opposite paths, whose response is as large
  on both sides, from passing for an arrival; its price is a third path: with one 48 samples either
  side of the strongest and the later the stronger, the burst starts at the strongest, 48 late.
  At 500 Hz the pair does not separate paths 2 ms apart (its lobe is 98 samples) and the prefix
  holds twice the delay: no placement. Unlike the withdrawn fit (rx.md, Held-out wideband LTS
  timing experiment) it subtracts no fitted path, so a close pair's sidelobes cannot pass for an
  arrival. Measured on held-out seeds 80401-80600 (`sync_cost --acquire chirp|short-chirp --place
  chirp|lts --tx-clip station`, the short prior exact), correct frames of 200 with the true place /
  the chirp's / the pair's:

  | Channel, rung, PEP dB | Full chirp | Short chirp |
  | --- | --- | --- |
  | Poor 6 at 15 | 182 / 180 / 179 | 180 / 174 / 180 |
  | Poor 9 at 25 | 198 / 196 / 197 | 198 / 182 / 198 |
  | Poor 9 at 30 | 200 / 199 / 200 | 200 / 185 / 200 |
  | Poor 12 at 30 | 197 / 182 / 194 | 195 / 155 / 195 |
  | Moderate 9 at 20 | 145 / 145 / 145 | 152 / 149 / 150 |
  | Moderate 12 at 30 | 195 / 193 / 195 | 195 / 191 / 195 |
  | Good 9 at 20 | 157 / 156 / 156 | 158 / 156 / 156 |
  | Good 12 at 30 | 189 / 189 / 189 | 189 / 189 / 189 |
  | AWGN 9 at 18 | 200 / 200 / 200 | 200 / 200 / 200 |

  One frame a trial: a burst's later members share its place, so a late lock costs them together.
- **Measured at 64 ms gaps** (chirp_probe, the same 200 seeds): found 173 / 193 / 195 / 199 on
  Good at -6 / -3 / 0 / +3 dB, 169 / 187 / 196 / 200 on Moderate, 156 / 187 / 195 / 197 on Poor
  (25 ms: 174 / 194 / 196 / 199 and 158 / 188 / 194 / 197); Poor at +3: lock mean 18.2, spread
  30.4 samples, CFO 8.9 Hz rms. The frames behind it, through the station's receiver: rate.md,
  Short chirps.
- **At 500 Hz** (`kNarrowShortChirp`): the band's sweep cut the same way, 0.25 s over
  1250-1750 Hz with 64 ms gaps, 0.628 s instead of 2.2 s. chirp_probe over the band's filter,
  `--band 1250:1750`, 200 paired seeds 27910001-27910200 a point, found of 200, then the lock's mean
  and spread in samples and the CFO error rms on Poor at +3 dB:

  | Sweep (whole chirp) | Good -6 / -3 / 0 / +3 | Poor -6 / -3 / 0 / +3 | Poor at +3 |
  | --- | --- | --- | --- |
  | 1.0 s (2.2 s, the full one) | 198 / 199 / 200 / 200 | 200 / 200 / 200 / 200 | -11.9, 44.2, 0.47 Hz |
  | 0.5 s (1.128 s) | 194 / 199 / 200 / 200 | 200 / 200 / 200 / 200 | 17.2, 35.3, 0.68 Hz |
  | 0.25 s (0.628 s) | 183 / 194 / 196 / 199 | 195 / 200 / 200 / 200 | 29.3, 35.6, 1.22 Hz |
  | 0.125 s (0.378 s) | 156 / 183 / 195 / 199 | 171 / 190 / 195 / 198 | 37.9, 38.9, 1.98 Hz |

  No false pair at any length. A quarter was built: an eighth saves 0.25 s more and misses 5.5 %
  more of Good's frames at -3 dB. Its phantom bound is 2 Hz, so past a prior of that bound rx reads
  the frame at the chirp's own estimate. What it costs the frames behind it: rate.md, Short chirps.
- **The SNR reading's projection follows the sweep rate** (`chirpProjectionSamples`). In
  1024-sample blocks the short chirp read 1.7-2 dB under the full one on Poor (robust_fer, both
  arms on the same seeds), 2.8 dB on two equal paths 2 ms apart: its sweep is four times as fast,
  so the late path lands 38 Hz off within a block (the full chirp's 9.6 Hz keeps 88 % of its
  power) and most of it left the projection. A block is now the full wideband chirp's 1024
  samples times the full rate over the chirp's, at most 1024 (short against the coherence time):
  256 for the short chirp, the full and 500 Hz chirps unchanged bit for bit. The two paths now read
  within 0.5 dB on either chirp (`aPathAtTheDesignDelayReadsOnEitherChirp`), and on Poor the short
  chirp reads within 0.3 dB of the full one (-2.70 against -3.02 dB at -3, 3.27 against 2.96 at
  +3, 60 seeds). The spread it costs: 0.170 against 0.158 at -6 dB, 0.119 against 0.116 at 0,
  unchanged at 20 (`chirpSnrReadingSigma`).
- Open: the OFDM anchor's window placement at the short lock (an
  18-sample bias and 30-sample spread on Poor), robust frames certifying the tracker (their
  residual CFO has no sigma yet, so a robust decode never certifies), and the 500 Hz chirp
  measured the same way.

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

The detector reports the winning pair and keeps no complex lag history.
Tests compare the complete detection across push sizes and exercise coincident
opposite sweeps and a pair pending at the end of a recording.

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
independence of level; the threshold against the budget; timing and CFO across +-100 Hz; every
chirp at -12 dB within 3 samples and 0.3 Hz; no detection in a minute of noise, nor beside
digital silence; on Moderate and Poor every chirp found with its CFO within tau k / 2 plus the
Doppler; a stray sweep at a tenth of a chirp's power one spacing before it, of either kind, leaves
the chirp alone in its order and at its start (whole or pushed in pieces), and a lone sweep is no
chirp; a chirp at +-100 Hz whose second sweep comes 48 samples early or late is found in its
order; chains of 4 and 6 sweeps one spacing apart, rising or falling, pushed a sample at a time
and never finished, report every chirp within `reportLag()` of its start (the old wait on rivals'
rivals failed 11 of these checks), rising chains keeping their last pair and a falling one both; a dual chirp with a sweep cut to any share (its head or tail, or the transmission's start lost through the second sweep), both orders and geometries, pushed a sample at a time in silence and at once under noise at 26 and 14 dB: never a chirp of the other order, and the chirp itself from 5 % kept; a 5 % share at either sign of 50-100 Hz of CFO, both cuts, orders and geometries, pushed whole, in 127-sample blocks and a sample at a time: the chirp in its order, on time and on its CFO wherever the share alone clears the threshold in the band (`test_chirp_cross_response.cpp`, with `kCornuChord` checked on the spiral); a leakage check whose crossing falls at the stream's first sample answers as it does after a sweep of real silence, whatever the stream holds later (`test_sweep_leakage.cpp`); the earliest-path level on synthetic clusters, an arrival whose skirt runs ahead of its
earliest path kept whole (two sweeps when its span counted from the first sample above the
threshold), every chirp at -8 dB within 3 samples and
0.3 Hz, and both sweeps' highest sidelobe at most 0.05; the SNR reading's spread its law at -12,
0 and 20 dB. `test_clock_tracker.cpp`: 100 ppm from the third burst within 2 ppm (one burst
never trusted); 0 ppm under 8-sample misreadings significant on under 0.5 % of 14,000 decisions,
by under 200 ppm; 100 ppm under them significant in 95 % or more of 2000 sessions, its interval
missing in under 0.6 %; a lone member, a 603 ppm line and a middle member 200 samples off move
nothing; a last (or first) member 32 samples late in two or three bursts misread alike is not
drift, while a ramp with the same ends is from its third burst; eight bursts of two members
never correct; the model follows eight bursts at -50 ppm after eight at +100.

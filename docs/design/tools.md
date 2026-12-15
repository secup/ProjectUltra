# tools

## Purpose

Measurement harnesses on the modem's own modules: they transmit with `tx`, receive with `rx` and
simulate with `sim`, and never hold a private copy of any of them (SPEC, tools). Each is one
executable under `tools/`, built with the modules.

## frame_probe

Known robust frames over an analog path, real or simulated, without any protocol: both ends draw
the same plan, so the reader knows every frame that was sent.

- **The plan** (`tools/frame_probe/plan.hpp`): `--repeats` rounds of every robust frame a session
  sends: the 16-FSK connect (320/1296), the 16-FSK control frame (160/648), the DBPSK connect
  and fast connect (320/1296, 320/648), the DBPSK and the DQPSK control frames (160/648,
  160/656). Each information block is drawn from its place in the plan; 2 s of silence lead and
  trail, 1 s between frames. Five rounds take about 2.5 minutes.
- **`frame_probe make --out probe.wav`** writes it: 48 kHz, 16-bit, mono, every frame at `--peak`
  (0.5 of full scale) as a one-member `tx::robustBurst`, its chirp in `--order`: `up-down` (a
  Connect's, the default: the same audio as before the option), `down-up` (link's mark on a data
  burst) or `alternate` (UpDown first, each shape in both orders round by round). The blocks drawn
  do not depend on the order.
- **`frame_probe read --in capture.wav`** decodes a recording of it (48 kHz WAV, PCM or float,
  `--channel` of several; or a raw `.f32`, 48 kHz mono float32, as the Windows capture probe
  writes) with `rx::RobustReceiver`, and prints every frame found with its channel
  SNR, carrier SNR, CFO, chirp strength and chirp order, then per shape what decoded of what was
  sent. With the channel's truth (`--snr-db`, `--dial-hz`) it prints each reading's error. A frame
  no shape decoded also prints every shape's reading (`RxEvent::tried`: bit information and
  carrier SNR). The probe matches chirps to played frames one to one (`match.hpp`).
  `sim` supplies the clock and offset. With one copy, decoded blocks identify their played
  starts, so `read` fits recording sample against played sample by least squares. This needs
  two distinct starts, a rate within 1000 ppm and every residual within 0.25 s. At 200 ppm
  the offsets alone move by 0.3 s over 25 minutes. Chirp order never enters the fit.
  For copies or an unsupported fit, each decoded block votes for its offset to each copy
  at nominal rate. Tied offsets more than 0.1 s apart leave the recording unplaced.
  From a unique vote the probe refits within 0.25 s while it gains decoded anchors, with
  the same rate bound.

  For independent anchor errors of standard deviation σ, the fitted place at played sample
  x has standard error `σ sqrt(1/n + (x - mean)² / Sxx)`. Here n is the number of anchors,
  mean their mean played sample and Sxx the sum of squared distances from it. Centering
  makes the fitted intercept and slope uncorrelated, with variances σ²/n and σ²/Sxx.
  The intercept absorbs constant delay. The [measured chirp lock spreads](sync.md#chirp-lock-error-measured)
  give σ of 27 samples wideband and 47 at 500 Hz. The current robust plan uses wideband.
  The three-standard-error band measures uncertainty in the line under a constant clock.
  It gives no coverage guarantee for correlated fading, sample slips or changing clocks.

  When a vote fixes the offset at played sample x₀ but no rate fits, the probe reports
  an unknown rate. At nominal rate the timing error at x is the anchor error plus the
  fractional clock error times `x - x₀`. Either sign is possible, so the half-width in
  samples is `3σ + 0.001 |x - x₀|`. The second term allows the full 1000 ppm clock range
  in either direction. At 48 kHz it grows by 48 samples per second, reaching the 12000
  sample match tolerance after 248.3125 s wideband or 247.0625 s at 500 Hz, measured
  forward or backward from the anchor. Supplied timing has zero half-width.

  Where the band's half-width exceeds 0.25 s the report counts the frame separately under
  ALIGNMENT-LIMITED. Each chirp claims the nearest remaining place within 0.25 s and the
  nearer of two chirps claiming one place keeps it. An unplaced chirp inside an uncertain
  prediction band also counts separately. These exclusions contribute neither a
  miss nor an outside chirp. The report counts every other chirp once (placed, outside or
  second), flags a decoded frame outside all places as ALIGNMENT-LIMITED, then compares
  sent and received order for placed chirps and for the subset no shape decoded.
  `--gap-s`, `--copies` and `--order` must match the player.
- **`frame_probe self-test`** (CTest `frame_probe_self_test`): two chirps near one frame and none
  near another give one placed, one second and one miss, and a chirp near no frame is counted;
  identical copies with one decoded leave the place ambiguous, both decoded agree on the truth,
  and a known offset is taken as it is; a 200 ppm recording with frames at 2, 8, 14 and 1502 s is
  fitted and all four placed. With only the first or the first two decoded the last place is
  uncertain. With only the last decoded all three earlier places are uncertain. Supplied
  timing places all four. Each geometry is checked at the unknown-rate limit and one sample
  beyond it. A 1 % slope is refused. The stray decode still counts outside at 1502 s, where
  the place is uncertain, and at 152 s, where it leaves a countable miss.
  Two separated pairs at 2, 8, 1496 and 1502 s fit at ±200 and ±1000 ppm. One sample past
  either clock limit over 1000 s is refused. In the sparse case only the 2 and 8 s frames
  decode and the second chirp is 96 samples late. The 14 s chirp remains assessable while
  the 1502 s prediction is uncertain. The tests bracket the extrapolation limit for each geometry
  and reject a direct fit with an excessive residual.
- **`frame_probe sim --snr-db S`** sends the plan through the channel server (`sim::Air`: a keyed
  radio, its ALC and PA, the path with `--fading`, `--dial-hz` and `--clock-ppm`, the receiving
  radio and card) and reads the recording: the prediction a real path is compared with. `--out`
  keeps the recording (a WAV, or a raw `.f32` by its extension).
- `--drive-db D` (sim) sets the sending radio's audio gain against the level where the probe's
  peak just reaches PEP, as an operator sets it: the truth stays the radio's PEP over the noise
  (the dial), so the readings show what a mis-set level delivers. Measured (AWGN, 5 repeats,
  seed 5):
  - underdriven by 6 dB, every frame arrives 5.4-5.6 dB weaker (the PA compresses 0.5 dB at PEP)
    and reads so: a reading that low on a real path points at the level, not the channel;
  - overdriven by 6 or 12 dB, the ALC holds the chirp and 16-FSK at PEP (readings within 0.2 dB of
    the dial) and the PA's compression raises DPSK's average power: at -5 dB DBPSK fast connect
    and DQPSK control decode 1/5 at drive 0, 4/5 at +6, 5/5 at +12. The simulator scores the
    channel's band only; on a radio that compression also splatters outside it.
- `--copies C` sends every frame C times in a row, unchanged, as a retried frame is (both ends
  must agree, like `--repeats`). The report counts each planned frame once, by any reception, and
  how many first decoded by joining receptions (docs/design/rx.md).
- `--require-all 1` makes `read` and `sim` exit 3 when a planned frame did not decode (CTests
  `frame_probe_sim`, `frame_probe_read` and their `_f32` pair: 10 dB, through a WAV file and a
  raw `.f32`).

### On the IONOS rig

Pi5 (player) -> IONOS channel simulator -> the recording laptop.

1. `frame_probe make --out probe.wav --repeats 5`, and copy it to the Pi5.
2. Set the IONOS: AWGN, a dial SNR, offset 0. Start recording on the laptop at 48 kHz (any
   recorder that writes a WAV, or the Windows capture probe's raw `.f32`), then play the file on
   the Pi5 (`aplay -D <device> probe.wav`), and stop the recording after it ends.
3. Read the IONOS's input level while the first frame plays. Every frame leaves at the same peak.
   The first one, the 16-FSK connect, has a constant envelope from 2.0 to 10.1 s into the file, so
   it reads like a sine at the peak:
   - with firmware 2.06, `INPUT_MVPP_MAXHOLD` (`STATUS`);
   - on older firmware, the front panel's `Lvl`, read by eye (write down that it was).
4. `frame_probe read --in capture.wav --ionos-dial-db D --ionos-input-mvpp V`.

The IONOS's dial is the S:N of a 1000 mV p-p sine over its fixed noise floor, so the channel SNR
on our scale (PEP over the noise in 3 kHz) is `D + 20 log10(V / 1000) - 1.29` dB whatever the
waveform; `read` prints its readings against that. Then `frame_probe sim --snr-db` at the same
SNR gives the simulator's prediction: the decoded counts, the SNR and the CFO should agree, and
where they do not, the simulator (or the reading) is what is wrong.

Measured (2026-12-13, the IONOS on firmware it set itself: MPG 20, CCIR Good, two paths 0.5 ms apart;
no serial control, so the level, not the dial, set the SNR):

- The truth: a 16-tone multitone at peak 0.38 played for 4 minutes before the frames, its received
  power over the noise of the pre-roll, on our scale (PEP = peak^2 / 2, its PEP 6.77 dB over its
  average): 26.67 dB at 0.38, so the six `frame_probe` levels (peaks 0.38 x 10^((S - 27.5) / 20))
  sat at +5.2, -0.8, -4.8, -8.8, -12.8 and -16.8 dB. Per tone the level's std over the 4 minutes
  was 5.54 dB (Rayleigh: 5.57).
- Played by a Windows laptop, recorded by the Pi5, cut per level, read with the truth (the Pi5's
  build c9da66ef: `frame_probe read --in seg.wav --repeats 5 --snr-db S --dial-hz 0`); then the
  simulator at the same true SNRs (build 1bd7c728: `frame_probe sim --snr-db S --fading good
  --dial-hz 0 --clock-ppm 0 --repeats 5 --seed K`, K = 11..18). Frames decoded, hardware of 5
  (simulator of 40):

  | true SNR | 16-FSK connect | 16-FSK control | DBPSK connect | DBPSK fast connect | DBPSK control | DQPSK control |
  | --- | ---: | ---: | ---: | ---: | ---: | ---: |
  | +5.2 dB | 5 (40) | 5 (40) | 5 (40) | 5 (39) | 5 (40) | 5 (39) |
  | -0.8 dB | 5 (40) | 5 (40) | 4 (37) | 3 (29) | 5 (39) | 3 (25) |
  | -4.8 dB | 5 (40) | 5 (39) | 3 (23) | 0 (8) | 4 (21) | 0 (12) |
  | -8.8 dB | 3 (33) | 4 (33) | 1 (7) | 0 (0) | 0 (7) | 0 (1) |
  | -12.8 dB | 3 (9) | 1 (12) | 0 (0) | 0 (0) | 0 (0) | 0 (0) |
  | -16.8 dB | 0 (1) | 0 (0) | 0 (0) | 0 (0) | 0 (0) | 0 (0) |

  The test: each cell's simulator rate p = (decoded + 0.5) / 41 (so a 0/40 or 40/40 cell is no
  certainty); the statistic is -2 times the hardware's Bernoulli log likelihood under those rates
  (a log score), -2 sum over the 36 cells of (k ln p + (5 - k) ln(1 - p)) = 78.281, against
  20,000 draws of 5 frames a cell from the same rates (Python's `random`, seed 1): 84 % of them
  score as high or higher (p = 0.84). It is not the grouped binomial deviance, which subtracts
  each cell's saturated likelihood (19.610 here, p about 0.80, a different test; at one cell of
  2/5 against p = 0.4 the deviance is 0 and this score is positive). Per frame type over the six
  levels, the hardware's count against the simulator's expectation (raw rates; smoothed in
  brackets): 16-FSK connect 21 against 20.4 (20.2), 16-FSK control 20 / 20.5 (20.4), DBPSK
  connect 13 / 13.4 (13.4), DBPSK fast 8 / 9.5 (9.6), DBPSK control 14 / 13.4 (13.4), DQPSK
  control 8 / 9.6 (9.8), the largest gap 1.6 frames. What this resolves: the hardware is
  consistent with the simulator for these six frame types, at these six levels, on this one
  IONOS setting (CCIR Good); a large p is no equivalence margin, and 5 frames a cell resolve
  about 2 dB of a waterfall, not less.
- The readings (`read`, against the truth), at the five levels where a frame decoded (at -16.8 dB
  none did, so there is no reading there): channel SNR -1.33, +0.06, +0.15, -0.67 and -0.36 dB off
  from +5.2 down; the dial -0.036, -0.010, +0.029, +0.257 and +0.020 Hz off 0.
- A connect ladder over the same channel (`station_live`, both ends' levels stepped together)
  connected at -11.6 dB and failed at -17, where `connect_sweep --fading good` gives 10/10 at -11
  and 0/10 at -17.
- So on this channel the measurements find no difference between the simulator and the IONOS at
  this resolution, and the simulator is faster and repeatable; the analog rig's remaining value is
  what no channel model holds (sound cards, the OS's audio, clocks, real radios).

## ack_probe

The tone ACK measured through the modem's own receiver (`tools/ack_probe`): phy's tones, sim's
transmitter (peak-limited), path and receiver, and `rx::AckReceiver` under a window link would
give. Trial t runs on seed + t, whatever `--jobs` (threads), so a cell is reproducible from its
command line.

```
ack_probe fer --snr-db -13[,-12,...] [--fading awgn|good|moderate|poor] [--dial-hz 37]
              [--cfo-error-hz 0] [--window-s 1.5] [--trials 400] [--seed 1] [--jobs 1]
              [--require-all 0|1]
ack_probe noise [--trials 20000] [same channel options] [--seed 1] [--jobs 1]
ack_probe self-test
```

- **`fer`**: per SNR, ACKs at uniform starts over the window (after half a second of the channel's
  noise), decoded under the genie acceptance (the sent block): one markdown row with the FER and
  its 95 % Wilson interval, and the decoded ACKs' worst start error. The window is told the dial
  plus `--cfo-error-hz` (link's tracking error). `--require-all 1` exits 3 when any trial failed.
- **`noise`**: the channel's noise alone over the window. The acceptance refuses every block, so
  the decoder offers each iteration's decisions, as it would against a check that never matches.
  wire's check (`wire::ackAccepts`) accepts a block under key k exactly when `wire::crc24` of its
  content XOR its stored CRC equals k's low 24 bits: that XOR is the block's accepting seed. A
  window whose blocks have D distinct seeds is accepted under exactly D of the 2^b keys of a b-bit
  check, so its false acceptance averaged over the keys is D / 2^b, with no independence assumed.
  The table gives the windows' mean and standard error for b = 6, 8, 10 and 24, the last being
  the false ACK per turn. Also the windows that offered a block, the candidates per window (mean,
  distinct, most) and the window's best sync statistic on noise (median, p99, p99.9, max). A
  window must give exactly one event, else the run stops.
- **`self-test`**: the trial runner (a thread that fails to start leaves the others joined and is
  reported; a trial's exception is reported; one job and two agree in order; workers that cannot
  be stored are reported before any starts: room for them is taken first, since a joinable thread
  destroyed while unwinding would end the process), the estimator
  against wire (a block `wire::sealAck` sealed under a key gives that key's seed, and
  `wire::ackAccepts` takes it under that seed alone), distinct seeds among repeated blocks, and D
  seeds accepting under exactly D of the 2^8 keys, by brute force over 200 windows.
- A malformed command line exits 2.
- **In CI**: four ACKs at 0 dB on Good all decode over two jobs; the noise mode over four windows;
  the self-test; a misspelled option and noise given an SNR, refused.

## ofdm_fer

The OFDM data frame's frame error rate through the modem's own OFDM receiver (`tools/ofdm_fer`),
the M4 gate's measurement (SPEC, M4): random information, fec's turbo encode, phy's modulator,
sim's path and receiver, then phy's front end, LTS reading, channel estimate and soft bits into
fec's decode, judged against the sent information. Frame f of a point runs on seed + f, whatever
`--jobs` (threads).

```
ofdm_fer --rung 4[,5,...] --snr-db S[,S...] [--fading awgn|good|moderate|poor]
         [--geometry wide|narrow] [--prior chosen|design|channel] [--pilot-spacing 0]
         [--noise truth|read|flat|residual] [--estimate read|truth|oracle|redecode|resoft]
         [--if-filter LOW,HIGH]
         [--frames 200] [--seed 1] [--jobs 1] [--dial-hz 7.3] [--require-fer F]
         [--outcomes FILE] [--advance A] [--lock-error E] [--tx-clip C]
         [--frame-cells N] [--cp N] [--clock-ppm P] [--observations N]
         [--extrinsic-scale A] [--reliability FILE]
```

- `--estimate` sets the channel estimate the decoder is handed (`ofdm_fer/decode.hpp`,
  `genie.hpp`). `read` (the default) is the receiver's own. `truth` is the channel itself: the
  frame is heard a second time through the same path by a noiseless copy of the receiver (the
  same IF filter and card clock), and each data cell of that copy over the cell sent is the
  channel at the cell, everything between the modulator and the FFT included; its error is 0.
  It is the ceiling of every channel estimate (the Doppler's ICI is in the copy's cells, under
  -27 dB on ITU Poor; run it without `--tx-clip`, whose distortion the copy also holds).
  `oracle` is the receiver's estimate with every data cell known (phy's data-aided estimate,
  phy.md): the bound of any data-aided estimate. `redecode` reads a frame that fails once more,
  its own decode's hard decisions re-encoded as known data cells, and counts it decoded when
  either read passes; `resoft` the same with its bits' extrinsic information (fec's posterior
  less the soft bit given, so no cell's observation counts twice) as soft symbols, each cell's
  mean and variance over the constellation. The row's geometry column and the outcomes key (`/est-truth`, ...) name a
  non-default estimate, so its rows never pair with the receiver's as if only the noise differed.
- `--extrinsic-scale A` (0 < A <= 4, `resoft` only) scales the extrinsic LLRs by A before they
  make the soft symbols (a max-log decoder's overconfidence). Every `resoft` row is followed by a
  `reliability` line: the scaled extrinsic on the failed first reads, by |L| bin, each bin's
  bits, the error rate its |L| predicts (1/(1+e^|L|)) and the rate measured against the bits
  sent; `--reliability FILE` appends the same per frame as CSV (`kReliabilityHeader`: the
  frame's outcome columns, the first read's stop and whether it was re-read, then one line per
  nonempty bin with its bits, wrong signs, predicted errors and log loss in nats). The decode
  stops on the sent information (a genie), so wrong accepts are not measured
  here. `--observations N` (8..256) sets each cell's estimate's budget in place of phy's 32, a
  CPU comparison. Both name themselves in the outcomes key (`/xsA`, `/obsN`).
- `--cp N` varies the wideband cyclic prefix for measurement, from 96 samples to at most
  one FFT (1024). The LTS, carrier plan and information per frame stay fixed. Compare at
  equal PEP with `--tx-clip` and charge every symbol, including both LTS symbols, for its
  prefix. Goodput is the fraction decoded times information bits times 48000 divided by
  frame samples. This excludes acquisition and turnaround. The production shape stays fixed.
- `--clock-ppm P` sets the recording card offset within ±200 ppm. A negative value means a
  slow receiver. The simulated card resamples the radio output before the analytic filter.
  The receiver removes the known dial offset in its own Hz and keeps a nominal symbol stride.
  Assume a perfect lock at the midpoint of the sweep centres. For spacing S and sweep length T,
  the first LTS lies (3S − T)/2 nominal samples later (31200 wideband). The grid error there
  is −P × 10⁻⁶ × (3S − T)/2 samples, plus any supplied lock error. The tool isolates this
  clock walk and the resulting carrier offsets. It does not simulate a chirp detection.
  The outcomes key records geometry, nonstandard cell count if any, resolved CP, then
  nonzero clock offset if any. Examples include `wide/cp128`, `narrow/cp192` and
  `wide/648/cp120/ppm-50`. Explicit defaults give the same key. When reading archived
  outcomes, `paired_outcomes.py` supplies 96 for an omitted wide CP and 192 for an
  omitted narrow CP. A comparison can never silently pair different prefix lengths.
- `--advance A` opens the FFT window A samples (0 through the CP) before each body.
  The default is 24 wideband and 48 at 500 Hz (phy.md, Guard interval). A nonstandard
  wide prefix uses floor((CP - 96) / 2). With `--lock-error E` the grid is placed E samples
  late (negative: early) against the truth, |E| up to the CP. Together they measure the timing
  margin an advance buys: a lock E late is free of the next symbol while E <= A, and of the
  previous symbol's echo while -E <= CP - tau - A. Either given, the geometry column says so
  ("500 Hz, advance 4, lock 8"), and the `--outcomes` columns always carry both as read (the
  default advance resolved, by the one resolver the grid uses), so arms read at another timing
  never pair. Parsed in `ofdm_fer/plan.cpp`.

- One markdown row per rung and SNR (per-carrier Es/N0): frames decoded, the FER and its 95 %
  Wilson interval, the mean turbo iterations, v1's measured 50 % point on wideband ITU Good
  where v1 has one (its in-band SNR + 0.35 dB), the dial and the first frame's seed, and with
  `--noise residual` the frames the residuals read (the others took the LTS reading), the frames
  with a carrier they did not cover (it keeps the LTS reading) and the reading's mean rise over
  the LTS reading in dB ("-" for another noise). Every input is printed as given (SNR, filter
  edges and dial unrounded), so a row can be run again.
- `--outcomes FILE`: every frame's outcome appended to FILE as a CSV line (`run,rung,geometry,
  channel,if_filter,dial_hz,pilot_spacing,advance,lock_error,prior,noise,tx,snr_db,seed,decoded,
  residual_read`: run is the invocation's own id, every input as given, the advance as the grid
  read it; a header starts a new file), so arms run on the
  same seeds can be compared frame by frame, not only as totals. A file that cannot be opened,
  or holds another header, exits 4 before the table's header and any frame, and is left as it
  was; a write, flush or close that fails exits 4. The header is read through one stream and
  closed before another appends (a stream that reads then writes needs a reposition between, C11
  7.21.5.3; MSVC's runtime dropped the rows without one), in binary, so every platform writes LF.
  `residual_read` is 1 when the residuals covered at least one carrier. `tx` is `phy` without
  `--tx-clip`, else the arm (`plain`, `clipC`). A file of an older header (before `tx`, or before the advance and lock error) is refused.
- `--tx-clip C` (0.5..10, tx's supported clip range): the transmitter's frame instead of phy's
  (`tx::ofdmFrameOnAir`: through the OFDM band's in-band filter, its envelope peak the PEP), every
  point run twice on the same seeds, bits and noise: `plain` without peak control, `clipC`
  clipped at C x the envelope RMS (4 passes, data scaled by 1/a). The SNR is then the channel
  SNR, PEP over the noise in 3 kHz (sim.md), not per-carrier Es/N0: the two scales never pair.
  Two more columns: the data cells' coherent Es/N0 as delivered (per carrier, the filter's
  response inside it) and that coherent power over their distortion (data SDR, dB), which decodes
  nothing: the clip's noise, on the data cells alone, where rx's LTS and pilot noise readings do
  not see it. `--noise
  truth` prices the Doppler's ICI on the rendered frame's own cell power.
  For each rung the tool renders every TX arm once before the sweep. It takes the longest
  precursor and the longest tail separately, measured around the nominal PHY frame. Each
  recording keeps the full render and fills the remaining space on either side with zeros.
  The first LTS prefix then lands on the same absolute sample in every arm, and the path,
  receiver noise and card resampler cover the same interval for each seed. Equal supports
  keep their original timing. A render outside that interval fails the run.
  Only the recording is padded. Key-down duration for goodput stays the transmitter's.
  TX outcome geometry ends in `/preN/postM` with those two margins in samples, so a run
  with different margins or an older untagged run cannot pair with it.
- `tools/ofdm_fer/paired_outcomes.py --arms A B [--by noise|tx] [--shift] [--max-penalty L] FILE...`: two arms of those files
  paired frame by frame, the arms values of the noise column (the default) or of tx (a frame is
  its setting, the other of the two columns, the advance and the lock error included, and its
  seed; a pool holds them fixed too: arms read at another window are other frames, never paired).
  `phy` against a rendered TX is a usage error (exit 2): their SNRs are on different scales.
  `--shift` adds each curve's (a setting without its SNR) 50 % point per arm and B - A, the SNR
  B needs beyond A, with a 95 % interval resampling whole seeds (one draw for both arms): the
  first crossing from the low-SNR side, interpolated in logit(FER) between the grid points that
  straddle it (FER held half a frame inside 0 and 1). A curve past the grid's edge is a range
  there ([-inf, lowest] or [highest, +inf]: "below X", "above X"), and B - A the range its ends
  allow; the interval takes the 2.5 % point of the draws' lower ends and the 97.5 % of their
  upper ends, the draws past the grid counted (the last column), never dropped. It also prints
  the one-sided 95 % upper bound on B - A, the bound tx.md's clip rule reads (A the best clip, B
  a gentler one): the smallest of the draws' upper ends that 95 % of them lie at or below, +inf
  when more than 5 % are open above. `--max-penalty L` (with `--shift`) adds whether that bound
  is within L dB, compared unrounded. `--self-test` checks the bound's convention. An SNR has one
  spelling (0 and -0, 10 and 10.0 are one point: a frame given twice). Per setting: both, A only, B only,
  neither. Per pool (geometry, channel, IF filter, dial,
  advance, lock error, prior): the difference in decode rate
  with a 95 % interval as independent pairs and one resampling whole seeds (a seed's frames share
  bits, channel and noise across a run's SNRs and rungs; 10000 resamples, a fixed generator).
  Another header, a short line, a `decoded` or `residual_read` other than 0 or 1 (never counted
  as a loss), a frame given twice for one arm or held by one arm only exit 1, naming the file and
  line where there is one.
- The frame is v1's production size: 2592 data cells at every modulation (QPSK 8 x 648 air bits,
  8PSK 12, 16QAM 16, 32QAM 20, 64QAM 24), the information the rate's share in whole bytes.
  `--frame-cells N` (8..2592, a multiple of 8: whole bytes at every modulation) measures a shorter
  frame instead, a tool-only comparison (phy's 2592 stays production; Mac, 2026-12-13: the 500 Hz
  frame against a quarter frame on Good and Moderate, by goodput). The row's geometry says
  `N cells` and the outcomes' geometry `wide/N` or `narrow/N`, so a shorter frame never pairs
  with a production one; 2592 given is the production frame and named as the default names it.
  The codeword must also be the codec's (fec::isValid: some information and its 12 tail bits,
  n <= 6k + 12), a constraint that depends on the rung: 8 cells leave rung 4 no information and
  rungs 5-8 and 10 short of the tail, 16 cells rung 7. A plan naming such a pair is refused
  whole, before any row (648 cells is valid on every rung).
- `--prior chosen` (the default, the receiver's): each frame chooses its own
  (`phy::choosePrior`); `design`: the design channel's (ITU Poor; every measurement before
  2026-12-14); `channel`: the profile's own. `--pilot-spacing 0` is the
  geometry's own (`phy::pilotSpacing(geometry, rung)`: 8 wideband, 6 at 500 Hz); 1 is refused.
- `--noise`: what the estimate and the soft bits take as each carrier's noise. `truth` (the
  default): the noise and the Doppler's ICI the channel put there, times the IF filter's power
  response at the carrier as received (its frequency plus the dial). Behind a filter that is a
  model reference, not the noise in the FFT bin: a bin integrates the filtered spectrum, so the
  passband's noise leaks into a cut carrier's bin. `read`: the frame's own LTS reading
  (`phy::noisePerCarrier`); `flat`: the LTS difference's mean over the band, one noise for every
  carrier; `residual`: the pilots' leave-one-out residuals (`phy::residualNoise`, from the LTS
  reading's estimate), then the frame estimated again with them; a frame whose residuals give
  no reading keeps the LTS reading and is counted (the row's last column), never relabelled.
  `truth` takes no value from the LTS difference, but its frame still needs a heard
  pair (the estimate's residual CFO and channel reading): a frame whose LTS pair was not heard
  is lost in every mode, and in `read` and `flat` one whose difference gives no reading too.
- `--if-filter LOW,HIGH`: the receiving radio's IF filter, its -6 dB edges in Hz
  (`sim::IfFilter`, 100 Hz skirts); the frame is read past its delay. Designed once before any
  worker starts, at the receiver's 48 kHz, and refused unless `sim::IfFilter::design` builds it
  (`sim::isValid`: finite edges, the lower skirt above 0 Hz, the passband wider than one skirt,
  the upper skirt below the Nyquist frequency, a length within `kMaxIfFilterTaps`; and taps that
  keep the promise at an odd length from the Kaiser estimate up to twice it). `--snr-db` takes
  -60 to 120 dB, `--dial-hz` -100 to 100 Hz: the SPEC's acquisition range, which is the bound's
  reason. (Past it, at -1000 Hz, the wideband band crosses 0 Hz, and in the tool's wideband
  fixture no frame decodes; the 500 Hz band, carrier centres 1265.6-1734.4 Hz, does not cross
  it, a statement about the band only.) Each refusal exits 2 with the usage line, and CTest checks
  the exit code and the output together (`ofdm_fer/expect_exit.cmake`), with the accepted boundaries and
  fractional inputs given back exactly in the row.
- What it leaves out, so a row is a controlled decoder comparison, the decode chain's ceiling,
  not the link's: sync (the dial is removed exactly, and the frame's start, the IF filter's
  latency and the stride are known, the window at the centre of the CP the design channel leaves
  free) and tx's peak control; a decode is judged by the true bits; with `--noise truth`, rx's
  noise reading too.
- `--require-fer F` exits 3 when a row's FER is F or more; a malformed command line exits 2.
- **In CI**: QPSK R1/2 at 12 dB on Good decodes all 8 frames over two jobs, with the true noise
  and with the frame's own reading; refused on the command line (the usage line, exit 2): a
  robust rung, a pilot spacing of 1, an unknown noise, a reversed filter, a filter from 0 Hz, one
  narrower than its skirts, one past the Nyquist frequency, an SNR of 500 dB; spacings 0, 2 and
  32 run; a row reports the geometry's own d (8, 6) and an explicit one.

## burst_replay

Calibrate the OFDM predictions in [rate.md](rate.md) before comparing
controllers. A `transfer_sweep` hold call can step down or wait longer
after a missed ACK. Matching its turn numbers would compare different
parts of a fade. Here each wide DATA rung gets its own replay of the
same fixed schedule. Use full bursts of fresh payload and leave the
reply and turnaround time silent. Derive the cadence from the engine's
full turns and verify equal slot boundaries. Advance the same seeded fading,
noise and slow level streams through every sample, including silence.
Keep payload randomness separate and receiver history private to each
rung and seed. Hand the reader that arm's ClockTracker estimate. With
no robust members to train it, the tracker stays at its starting ratio.

Render with tx and read the descriptor and members with rx's burst
reader. Record each scheduled slot by profile, seed, air start, rung
and slot, including failures. Keep the descriptor verdict, read rung,
member information for all targets, re-read flags and DATA acceptance
after wire checks. Distinguish missing evidence from measured erasures.
A lost descriptor supplies no source prediction. Stop on an accepted
block that differs from what was sent. Neither the channel truth nor
another arm's outcomes enter the prediction.

Check slot probabilities against the corresponding target arm. For a
decision, freeze the source window at the scheduled ACK time and measure
target minus incumbent bytes per second from the **next** burst. Count
missing target slots as failures. Report unavailable predictions and
incomplete future windows separately. Check one-sided coverage on
selected climbs by evidence count, resampling complete seed trajectories
across all rungs and profiles together. Separate training, selection and
confirmation seeds. Refuse any overlap with 54201–55400. This measures
accepted payload capacity. Only whole calls test new acknowledged file
bytes, retransmissions and the cost of a change.

Run `burst_replay --seed 1071 --bursts 2 --snr-db 6 --fading poor
--qsb 3,60 --dial-hz 7.3` for one trajectory. The last three options
default to AWGN, constant level and zero offset. Use the same fading and
QSB choices as `transfer_sweep`, equal card clocks, PTT and a dial offset
within the chirp search. SNR spans −60 to 25 dB for lost-anchor controls.
A stream must fit the wire offset field. All wide rungs run by default.
`--rung R` derives the cadence from R and checks the other rungs against
it. Join **all** arms before scoring. CTest compares an isolated worker
to its rows in a two-turn, ten-rung run with fading, QSB and dial offset.

The read-budget study pairs `--reads unrestricted` (the default) with
`--reads slowest` on the same binary and schedule. The latter takes
`kSlowestStationDecodeCosts` from the engine and allows one primary
read after the last place. Check the station's answer envelope and the
airtime for a primary, alternate and re-read before rendering. Pass the
budget to the production burst reader. It decides which reads fit,
including after descriptor loss. Start each arm independently and keep
its own receiver history across turns. Never remove rescues after the fact.

Each completed rung also reports its seed, rung, digest of sealed DATA
blocks and read setting on stderr, including the three sample counts for
the slow station. Hash block bytes in transmission order with the same
FNV-1a as below, starting fresh per rung. Require a successful exit, the
expected setting and costs, matching block digests and matching per-turn
channel digests before pairing. Compare service over all slots and forecasts
on their own and common valid slots. Report the last place separately.
This study measures the receiver under a declared budget. It cannot measure
CPU time or whole-call goodput.

`stream_digest` checks the realized streams within a build. Start a fresh
64-bit FNV-1a each turn. Append each actual receiver noise draw, then,
at every 1 ms level tick, the level in dB and the complex path response
at the centre and one carrier above it (real then imaginary). Each double
goes low byte first. Include silence. The scorer rejects a mismatch
between any rows in a turn, including rows from separate workers.

CSV on stdout, one row per scheduled member. `air_start` is the zero-based
burst start in samples at 48 kHz. Associate a detected chirp with a burst
within one cyclic prefix of its expected arrival, including radio delays.
Use only the detected timing and offset for decoding. `read_rung` comes
from the reader event's modulation and code via `rx::rungOfShape`, even
on failure. Leave it blank for an unreported slot. Stop on an unknown
shape. Scoring rejects any disagreement with the scheduled arm.
`accepted` preserves
the actual DATA verdict, even on a fallback read. `service` requires the
descriptor as well. Count lost anchors and lost descriptors by burst on
each rung. An empty `iR` means unavailable information per coded bit, zero
means a measured erasure. `pR` is the shared `rate::memberOdds` result for
target R, empty for every target when the descriptor or evidence is missing.
`zR` gives the corresponding finite log odds from `rate::memberLogits` even
when the probability rounds to one. Both use 17 significant digits.
Discard a partial run on any error.

Score one wide trajectory with
`python -I -B tests/tools/score_replay.py NEW_DIRECTORY REPLAY.csv ...`.
Supply either all ten worker files or one complete run. A missing row
means a broken log. A missed transmission has rows with zero service.
The scorer checks the full schedule before publishing any report.

- `acquisition.csv` counts lost anchors and then lost descriptors among
  detected bursts. Other counts are in scheduled members.
- `calibration.csv` compares each source's zero-margin probabilities to
  each target's same-slot service. Report missing predictions separately,
  mean squared probability error (Brier) and mean log loss in nats. For
  log odds z use softplus(−z) on success, softplus(z) on failure.
  Keep counts and total losses for misses above 99% and successes below
  1%. `confident_errors.csv` identifies each of these slots and its loss.
- `reliability.csv` groups the same pairs at 0, .1, .3, .7, .9 and 1.
  Lower edges are inclusive, as is the final 1. Wilson 95% intervals
  describe the slot counts. Fading correlates slots, so use whole seeds
  for inference.
- `windows.csv` keeps four contributing bursts per fixed source. Each
  row gives expected payload bytes/s and the first post-ACK service.
  A missing forecast and a missing future are separate blank fields.
  The eligibility flag describes the source burst before choosing a move.

For training only, run
`python -I -B tests/tools/replay_horizon.py PLAN.csv NEW_DIRECTORY`.
Use the coverage plan below. Measure up and down separately within each
profile. Add `--pair S R` to isolate a directed pair. Scope `all` retains
every distinct source and target. `eligible` and `ineligible` split that
population by the source burst's climb eligibility. `positive_screen` screens for positive forecast
advantage on drops and eligible one-rung climbs, before any costs or bounds.
Supply all four policy options from coverage to add `selected` for actual
policy choices on the fixed arms. `settings.csv` records these inputs.

The primary `horizon_fixed.csv` follows the same forecasts at all six
lags, about 127 seconds in total at the wide cadence. For B turns, use
valid forecasts at zero-based turns 3 through B−1−6 inclusive. A short
window can follow a fade, so keep it. Show all such forecasts together
(`window=any`), then separately for four contributing bursts (`full`)
and fewer (`partial`). Form quintiles within each population. Use
`horizon.csv` as a secondary check with every origin and the available
observations at each lag. Longer lags in that table lose later origins.

In both tables, x is forecast target minus source payload bytes/s at
the decision. y is the same difference in service k turns later. Report
all forecasts, each sign and quintiles of |x|. Set cuts by inclusive
nearest ranks before looking at future service. Ties stay together, so
empty quintiles are written with zero counts. Count absent forecasts separately. Exclude and
count right-censored futures. A known future without service contributes
zero bytes for that arm. Keep wins, ties, losses and both paired means.

The through-origin slope at lag k is sum(x y) / sum(x²). Resample whole
seeds together for a central 95% interval, keeping the cuts fixed and
placing undefined draws at the adverse end for each limit. Suppress
limits with fewer than two contributing seeds. A zero denominator gives
no slope. Accumulate the slopes times the turn duration in seconds up to
each lag, stopping at any missing slope. Accumulate each resampled
curve using the same seed draw at every lag, then take its interval.
This curve fits no policy.

After review, compare the screen estimate H₀ with H₁ from `selected`
at H₀ and fixed costs and bounds. Keep H₀ if H₁ falls inside H₀'s
whole-seed interval. Otherwise report one more check at H₁. Keep the
tables separate and report continued disagreement.

Keep each seed's profiles and rungs together. Use 2001–2600 for training,
2601–3200 for selection and 3201–3800 only for final confirmation.
Other permitted seeds are smoke tests and stay out of these sets.

Pool trajectories with
`python -I -B tests/tools/replay_panel.py PLAN.csv NEW_DIRECTORY --split training`.
Use the same plan format and seed checks as coverage below. For each
profile (channel, SNR and dial offset), source and target, pool the slot
counts and sums before dividing. Keep acquisition totals, raw confident
errors and the run keys in `trajectories.csv`. Report both all seeds
and the number contributing at least one forecast to a pair or bin.

`observed_se` and `loss_se` use whole seeds. For m seeds with sums y_i
and forecast counts n_i, let r be the pooled mean. Its linearized
standard error is sqrt(m/(m−1) × sum((y_i − r n_i)²)) / sum(n_i).
Empty seeds contribute zero to the sum of squares. Leave uncertainty
blank with fewer than two contributing seeds. The Wilson columns remain
descriptive slot intervals.

For a **specified** policy, run
`python -I -B tests/tools/replay_coverage.py PLAN.csv NEW_DIRECTORY
--split training --horizon-s H --up-s U --down-s D --bounds-s B1 B2 B3 B4`.
The plan has columns `trajectory,file`. Give every file from one run
the same trajectory name, with paths relative to the plan. Supply at least
five whole seeds with the same set of channel, SNR and dial settings.
Use `selection` or `confirmation` for the corresponding held-out set.
Keep the plan and policy with each result. A bound can be `inf`.

`climbs.csv` gives each possible one-rung climb and the actual choice
against hold and all drops on that fixed source. A hold issues no
command (kNoRung), labelled in the file by the unchanged source rung.
No arm has a previous failed climb. H and the costs come from the caller.
For forecast and next-turn rates separately, surplus in bytes is
`H × (U_r − U_s) − C × U_r`. A switch loses C seconds of service at
the target r, with the cost for the direction of the move. The horizon
report uses the same rule for its `selected` scope. The error is forecast
minus realized surplus. The scale is the larger forecast rate in bytes/s. A
selected climb is covered when its error is at most Bn times that scale.
Keep both missing forecasts and missing futures visible on each row.

`coverage.csv` groups by contributing burst count. Pool covered over
scored **selected** climbs. The lower one-sided 95% percentile uses
10,000 draws of whole seeds, with all profiles and rungs together.
Report draws without scored selections. Count them below the measured
draws for the lower rank and leave it blank if that rank is undefined.
Report the number of seeds with selections alongside the interval.
These fixed-source checks cannot establish retry costs or call goodput.

## connect_sweep

The M2 gate (SPEC, M2). Two whole stations, each a `StationCore` behind its own `sim::VirtualCard`
and radio on `sim::Air`: A calls B, and a call counts **only when both ends are Connected**, each
exactly once, by the timeout. That one predicate (`passed`) makes the count, the connect times,
the failed seeds and `--require`. A run ends when both are connected, when A gives up after its
attempts, or at the timeout; the air never runs past the timeout.

```
connect_sweep --snr-db -12[,-10,...] [--fading awgn|good|moderate|poor] [--dial-hz 7.3]
              [--clock-ppm 100] [--vox 0|1] [--seeds 5] [--seed 1] [--timeout-s 300] [--require N]
              [--require-judged 0|1]
connect_sweep --self-test
```

The command line is read strictly: an unknown or repeated option, an empty SNR list, or a value
that does not parse whole (a non-finite number, a seed or count that is not an unsigned integer)
exits 2.

- **The stations.** The SNR is each sender's PEP over the other's noise in 3 kHz, both ways. Each
  radio's dial is off by half of `--dial-hz` and each card's clock by half of `--clock-ppm`, in
  opposite directions. Keying is PTT by CAT (50 ms command, 15 ms T/R, 20 ms recovery) or VOX
  (30 ms attack, 500 ms hang). Each station is told its radio's keying in samples and its card's
  input latency (`VirtualCard::inputLatencySamples`); the card plays position k at air sample k. The
  decode bound is 100 ms until C_max is measured.
- **The truth** (SPEC's "SNR and CFO truth tests inside their bounds"). Every frame either end
  heard, decoded or not, has its `FrameEvidence` read against its path's truth (`sim::Air::truth`):
  the channel SNR against the pair's SNR, the CFO against the dials' difference. At +100 ppm
  the wideband UpDown chirp used for connect has a raw clock bias of -0.006 Hz. The
  [bias depends on geometry and order](sync.md#clock-bias-in-chirp-cfo-and-timing), and
  `FrameEvidence` includes any residual removed during demodulation. On AWGN
  each frame's SNR reading lies within 4 standard deviations of its law at the true SNR
  (`sync::chirpSnrReadingSigma`, 0.14 relative at -12 dB) and its CFO within 0.3 Hz. On fading a
  frame reads its own fade, so the row's mean power ratio lies within 4 standard errors of the
  truth (judged from 20 frames), and each CFO within the multipath phantom tau k / 2 plus the
  Doppler plus 0.3 Hz (1.6 Hz on Good). A reading outside its bound goes to stderr with its seed,
  its frame and how long before it the hearer's own key-down ended, both on the hearer's input
  stream: the key-down's end on the air plus its card's input latency (a chirp inside its own VOX
  hang is partly unheard).
- **The truth is complete or the gate fails.** A missing reading must fail the gate, never pass
  for lack of anything to compare. Each seed is checked before the pool: one reading per frame
  each end found, and on a passed run at least one per end (a call connects only on frames both
  ends heard). A reading with a non-finite error or a sigma not finite and positive is invalid
  and fails the row (a NaN fails every comparison, so a max ignores it). An empty pool is not
  within its bounds.
- **The SNR claim is the sign-off's.** A fading row's SNR is judged from 20 frames, and one
  seed's call gives each end 1-3. So the judged SNR is the command's requirement
  (`--require-judged 1`, every sign-off row), not every row's: a smoke check proves the call
  connects with both ends' readings present, valid and within the CFO bound, and the sign-off
  adds the SNR. A row's SNR unjudged under `--require-judged 1` fails it.
- **The output.** One markdown row per SNR: passed seeds, connect time (the later end's
  Connected, median and max, passed runs only), A's key-downs (until connected, or in all; every
  run counts), the seeds that failed, and the truth: frames heard, the worst SNR reading in its
  law's sigmas, the mean SNR error with its standard error, the worst CFO error, within or
  OUTSIDE, and what kept it from the gate (SNR not judged, invalid readings, uncovered seeds).
  Each failure's details (connects per end, frames found and decoded per end, whether A gave up)
  go to stderr, for the bug report. A row short of its gate exits 3: fewer than `--require N`
  seeds passed, a seed's truth short, the truth invalid or outside its bounds, or under
  `--require-judged 1` its SNR unjudged.
- **In CI.** Two cells, one seed each (smoke checks, not the gate): -12 dB AWGN with PTT, and
  -8 dB Good with a 7.3 Hz dial offset, 100 ppm and VOX. Also `--self-test` (the row logic, the
  truth's bounds, its coverage and validity: an end's readings dropped, a seed dropped, NaN SNR
  and CFO errors, a bad sigma; a 10-frame fading row meeting a smoke check but not the sign-off,
  a 20-frame one meeting both; the one-seed smoke verdicts: a clean call passes, a failed call, a
  missing direction, a frame without its reading, an invalid or out-of-bound CFO fail; and the
  parsing), three command lines that must be refused, the AWGN cell with its timeout set just
  before its connection (16.7 s), which must not count, and the Good cell under
  `--require-judged 1`, which one seed cannot meet.

The gate, seeds 1-20 per cell, each row one command:
`connect_sweep --seeds 20 --seed 1 --require 20 --require-judged 1` with `--snr-db -12`; `--snr-db -12 --dial-hz 7.3
--clock-ppm 100 --vox 1`; `--snr-db -8 --fading good`; `--snr-db -8 --fading good --dial-hz -50
--clock-ppm -100 --vox 1`. The M2 sign-off, measured (Release, macOS) on v2 at d2ffe542, with the
truth of #107, the sync fix of #105 and session's VOX retry fix of #106; every row exits 0:

| SNR dB | channel | dial Hz | ppm | keying | connected | connect s (median / max) | attempts (mean / max) | frames | SNR worst / mean error | CFO worst |
| ---: | --- | ---: | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| -12 | AWGN | 0 | 0 | PTT | 20/20 | 16.7 / 16.7 | 1.0 / 1 | 40 | 2.30 sigma / +0.09 +- 0.09 dB | 0.14 Hz |
| -12 | AWGN | 7.3 | 100 | VOX 500 ms | 20/20 | 17.0 / 59.3 | 1.1 / 2 | 43 | 2.22 sigma / +0.03 +- 0.08 dB | 0.18 Hz |
| -8 | Good | 0 | 0 | PTT | 20/20 | 16.7 / 98.6 | 1.2 / 3 | 48 | (fading) / -0.36 +- 0.38 dB | 1.46 Hz |
| -8 | Good | -50 | -100 | VOX 500 ms | 20/20 | 17.0 / 59.3 | 1.3 / 2 | 50 | (fading) / -0.47 +- 0.35 dB | 0.41 Hz |

The truth found two bugs on its first run. Sync's earliest path took the first sidelobe plus noise
for a path on ~4 % of chirps at -8 dB (a 1.37 Hz CFO error at -12 dB, fixed in #105). A Connect
retry keyed inside the answerer's VOX hang after an answer that failed to decode (seeds 2 and 6:
half the chirp unheard, the SNR 2.5-3.5 dB low, fixed in #106).

Around the gate (5 seeds per cell, all connected): AWGN -14 dB needs 4.2 attempts on average
(median 94 s); AWGN -10 to +10 and Good -10 to +10 connect at the first attempt or the second;
Moderate and Poor at 0 and 10 dB at the first.

## transfer_sweep

The M3 gate (SPEC, M3): a 1 KB file at -10 dB AWGN on every seed, goodput within 10 % of v1 or
better. The same two whole stations as connect_sweep (`tools/sweep_common`: one station builder
for both sweeps, so their radios, cards and keying cannot drift apart): A has a file queued
(`StationCore::sendFile`, random bytes from the seed) and calls B. A run counts **only when it is
delivered**: B took a file equal to A's (`takeFile`), A had it acknowledged (`FileSent`), and
neither end reported `TransferFailed` (nor A `CallFailed`), by the timeout. A handshake failure
ends the run. After connection, wait for A's FileSent or failure and B's FileReceived, failure
or disconnect, bounded by the timeout. Use StationCore's public API,
`sendFile`, `takeFile`, `call`, `period` (through `sim::Air`) and `poll`.

```
transfer_sweep --snr-db -10[,-8,...] [--fading awgn|good|moderate|poor] [--dial-hz 7.3]
               [--clock-ppm 100] [--vox 0|1] [--file-bytes 1024] [--seeds 5] [--seed 1]
               [--timeout-s 1800] [--jobs 1] [--require N]
```

The command line is read as connect_sweep's: an unknown or repeated option, an empty SNR list, a
value that does not parse whole, zero bytes, seeds or jobs, or over 64 jobs exits 2.

- **Goodput** is the file's bits over A's Connected to its FileSent, on the air: the sender's
  whole transfer, every burst, resend, ACK and turnaround in it. v1's gate reported the same span
  (the sender's transfer timer, start to done; the receiver's first-to-last decode over-reports).
  Each end's events are on its own card's clock, converted to the air's (`airSeconds`).
- **The output.** One markdown row per SNR: delivered seeds; goodput median, min and max and the
  transfer's median and max seconds (delivered runs only); the connect time's median; A's
  key-downs (mean over every run: CONNECTs, bursts); B's frames decoded of found per modulation
  (16-FSK, DQPSK, DBPSK), every run; B's TransferFailed count; A's ACK windows (answered,
  decoded, all), the share A heard no ACK in (unanswered windows) and the ACK faults (a window set
  too late to search, a decoded word that answered nothing: the call's logic, not the channel);
  and the seeds not delivered, each with its details on stderr. A failed seed's cause is the
  engine's own: the handshake (A's CallFailed), else the `TransferEnd` of A's TransferFailed
  (sends spent, no progress, link lost, peer closed), else B's (link lost, file corrupt), else the
  timeout.
  A row short of `--require N` delivered seeds exits 3.
- **Seeds in parallel.** `--jobs N` runs N seeds at once on threads, each its own stations and
  air; a run is a function of its seed alone (Inline stations), so the table is the same for any
  N.
- **In CI.** 150 bytes at 10 dB AWGN, one seed, delivered; and a misspelled option refused.

Measured (2026-12-13, v2 at 9ac48ebf, macOS, Release; seeds 1-20 per row, 1024 bytes). The rows,
in order, are these invocations:

```
transfer_sweep --snr-db -10 --seeds 20 --seed 1 --jobs 6 --file-bytes 1024
transfer_sweep --snr-db -10,-12 --fading awgn --dial-hz 7.3 --clock-ppm 100 --vox 1 --seeds 20 --seed 1 --jobs 6 --file-bytes 1024
transfer_sweep --snr-db -6,-8 --fading good --dial-hz 7.3 --clock-ppm 100 --vox 1 --seeds 20 --seed 1 --jobs 6 --file-bytes 1024
```

| row | delivered | goodput bps median / min / max | transfer s median / max | A key-downs | unanswered ACK windows |
| --- | ---: | ---: | ---: | ---: | ---: |
| AWGN -10 dB, 0 Hz, 0 ppm, PTT (the gate as written) | 20/20 | 53.0 / 46.9 / 53.0 | 155 / 175 | 9.1 | 0 % |
| AWGN -10 dB, 7.3 Hz, 100 ppm, VOX 500 ms | 20/20 | 51.8 / 45.9 / 51.8 | 158 / 179 | 9.1 | 0 % |
| AWGN -12 dB, same | 20/20 | 24.3 / 19.8 / 25.5 | 337 / 414 | 23.8 | 9.5 % |
| ITU Good -6 dB, same | 20/20 | 38.2 / 29.1 / 47.2 | 215 / 282 | 12.1 | 9.0 % |
| ITU Good -8 dB, same | 20/20 | 30.2 / 21.6 / 35.6 | 276 / 380 | 16.3 | 16.0 % |

- **The medians** are each column's upper middle of 20 (the 11th smallest), sorted on its own: the
  goodput's and the seconds' medians can come from different seeds (Good -8 dB: 8192 bits over
  276 s is 29.7 bps, not the 30.2 shown).
- **Ceilings** (SPEC): the raw information rate of the robust data rungs, 4 bits per 1024-sample
  16-FSK symbol (187.5 bps coded), is 46.9 bps at R1/4 (rung 1) and 93.75 bps at R1/2 (rung 2);
  a row above 46.9 bps ran rung 2 for part of its transfer. Shannon's limit in 3 kHz at the
  channel SNR (peak over noise, which a constant envelope's average power equals): 412 bps at
  -10 dB, 265 at -12, 970 at -6 and 637 at -8.
- **v1** (its GUI gate, 2026-11-22, the same span: the sender's transfer; 1 KB at 7.3 Hz on its
  peak-limited TX model; v1's CLAUDE.md floors table, `main`): about 20 bps at -10 dB AWGN (6
  seeds), one run at -12 dB (604 s), about 10 bps at -8 dB on ITU Good (2 seeds, 700-800 s). v1's
  scale put the burst peak 0.7 dB above its dial, so each v2 row is 0.7 dB harder than v1's of
  the same number. The gate's 10 % holds with a wide margin (about 2.6 times v1 at -10 dB).
- **Unanswered ACK windows** (1 - answered / windows) rise at -12 dB AWGN and on Good, and the
  sender's key-downs with them (9 to 24 at -12 dB). The count does not say why: a window goes
  unanswered when B missed the burst's chirp (no ACK sent), lost its members, searched late, or
  sent an ACK that A lost. Which of these dominates needs a matched comparison (the same seeds
  with a clean reverse path, then a clean forward one); none is claimed here.

### Whole OFDM calls

For the S5 comparison add `--arm hold|commands --rung N --out DIRECTORY` to
`transfer_sweep`. Use a fresh directory for each arm, built separately.
Both labels currently record `no_receiver_commands`. The live command
test below requires a controller build that reports `ofdm_rate_commands`
for the commands arm. In both arms the sender steps down after two
unheard turns. Rung 4 is the OFDM floor. The station supports only
`--geometry wide`. Use at
least five seeds, default 1001–1005. Keep tuning and acceptance runs
disjoint. The tool records the first seed and count and refuses any
overlap with the reserved 54201–55400 or wrap past the last 64-bit seed.
Jobs default to half the logical cores, at least one and at most 64.
Each worker owns a pair of stations.

#### Receiver gain

For SPEC's receiver check run the same whole-call plan with `--rx-gain-db G`
at −40, 0 and +10 dB. Both cards apply this amplitude gain to signal and noise
together. A path level change affects the signal alone. With explicit gain,
`summary.csv` records `rx_gain_db` and `calls.csv` gives `a_clipped_samples` and
`b_clipped_samples`. Each counts samples outside ±1 at that card's input before
resampling, including listening between bursts. Inspect these counts before
attributing a changed outcome to level sensitivity. A clipped waveform can
lose information.

Omitting the option keeps unity gain and omits the three fields. Compare
arms at equal gain. The clipped sample counts can differ as their calls diverge.
Run `tests/tools/test_level_control.py BEFORE_EXE AFTER_EXE NEW_DIRECTORY`
to check the default reports byte for byte and both explicit zero settings.

#### Slow changes of level

For the paired experiments in [rate.md](rate.md) add one of the following
to a whole OFDM call. Without either option the channel mean stays fixed.

* `--qsb 3,60` draws the slow change in dB with a standard deviation of
  3 dB and a correlation time of 60 s. The other predeclared pairs are
  `1.5,60`, `6,60`, `3,30` and `3,120`. Run all five for sensitivity.
  These are experiment assumptions. Each seed uses `sim::slowFade` on
  the separate `transfer_sweep:level` random stream with one-second knots
  through the timeout. Changing the slow fade leaves the Watterson and
  receiver noise streams alone. The random levels are never clipped.
* `--levels t0,d0,t1,d1,...` gives strictly increasing air times in seconds
  and changes in dB relative to each `--snr-db`. Start at zero seconds and
  reach or pass the timeout. Keep the explicit levels after addition in
  the sweep range of −12 through +25 dB. The simulator interpolates in dB
  and updates the gain every millisecond. Space knots one millisecond
  apart for a step. For example, with `--snr-db 20 --timeout-s 180` use
  `--levels 0,0,29.999,0,30,-18,69.999,-18,70,0,119.999,0,120,-18,159.999,-18,160,0,180,0`
  for two 40 s dips to 2 dB, 90 s apart. For a two-minute 20 → 0 → 20 dB
  excursion starting at 30 s use `--levels 0,0,30,0,90,-20,150,0,180,0`.

Both directions follow the same slow profile, including during silence.
Only the simulator and the scorer have access to it. The tool checks both
simulated paths against the plan. Profiled summaries state the v2 SNR
reference, transmitter PEP over noise in 3 kHz. A profile adds `/qsb-3-60` (or its chosen
pair) or `/levels` to the channel label. `levels-SEED.csv` records
`time_s,level_db` for the whole timeout, once per seed across the SNR grid.
Use the same settings and seed block for both arms. All three comparison
scripts check matching knots and full time coverage. The Shannon column
is the reference at the nominal SNR before the slow change. Keep these
trials separate from the stationary matrix.

Check stationary replay with
`python tests/tools/test_level_control.py BEFORE_EXE AFTER_EXE NEW_DIRECTORY`.
Supply two builds, the parent and the one with profiles. Every stationary
output file must match byte for byte, including the summaries. A third run
with explicit zero changes must keep the same events and outcomes.

#### Call records

* `CELL-SEED.csv` starts with station events in poll order. The sender's
  trace follows, then the receiver's, each in recording order. Each card
  has its own sample clock. For `data_sent`, `member` and `ack_sent`,
  `sample` is the end of the frames. For receiver decisions it is the
  control step that heard the frame. `chirp_at` is the anchor on the air.
  For each heard frame the tool subtracts that station's input latency
  from the capture start. This puts B's descriptor and member events
  on the same clock as its independently reported settlement.
  A file can arrive before the last repeat in a burst. The sweep drains
  the two queues between simulator steps, stops both stations at the end
  and finishes any open ACK window as `pending`. Overflow fails the run.
* `call` is local to one station. Match A's `turn` to B's `rx_burst`
  by the chirp anchors. Map A to B using the simulator's link truth,
  subtracting A's output latency scaled to B's clock and B's input
  latency from the offset. The anchors already exclude those buffers.
  Keep the radio delay. Allow one cyclic prefix either way, as in
  `sync_cost`. Ambiguity fails the run. A blank peer ID means there
  is no matching record. The deadline can interrupt a burst.
* Each reported DATA key-down has one `member` per slot, including
  padding repeats, and one `ack_disposition`. A `late_ack` answers
  no window. Compare the ACK fields on both sides. A `recut` gives
  the request, acceptance and resulting rung and epoch. A `settled`
  row gives the decoded and failed counts and the rung used to read
  the members. Its descriptor rung and epoch stay blank if unknown.
* On `decoded` and `failed` rows, `reread_attempted` records a second
  read using decoder feedback. `reread_accepted` records acceptance by
  rx. Match members at B to their settlement by the chirp sample.
  `reread` counts the members tried again. `rescued` counts only those
  whose second read passed both rx acceptance and the DATA parser.
  A refusal by the parser counts in `failed`. A repeated slot can count
  as another attempt but contributes no additional unique file bytes.
  `calls.csv` and `summary.csv` total these two counts over settled bursts.
  A frame still awaiting settlement at timeout keeps its own flags.
* `calls.csv` lists the zero-based cell index, SNR, seed, elapsed time,
  connect time when known and confirmed file bytes. `sent_rungs` counts
  reported DATA key-downs by actual rung. `acknowledged_bytes` counts
  A's confirmed file bytes and `covered_bytes` counts B's received
  file bytes. Each file counts once on whole delivery. Count
  through both verdicts on the air clock or charge the timeout. A handshake
  failure ends the call at the caller's failure. A peer that never accepted
  DATA can disconnect without a transfer verdict. Count that disconnect as
  the peer's end and still wait for the sender.
* In `calls.csv`, `connect_s` measures the time to the caller's first
  `connected` event on the air clock. Convert A's samples at its own rate
  (−½ of the signed relative clock offset). A peer connection alone leaves
  the field blank. A later reconnect does not restart the timer.
  In `summary.csv`, average only calls where A connected, including calls
  whose transfers failed. Leave the mean blank if A never connected.
* On `acknowledged` and `covered` rows, `offset` and `length` refer
  to the stream. Remove the eight header bytes and any bytes already
  counted on that side to get new half-open file intervals
  `[file_begin, file_end)`. Split a range across holes. Keep a header-only
  or duplicate record with both file fields blank. The checker replays
  each station's stream ranges in log order. Each new interval must appear
  on the row for the observation that first earned it. When one observation
  fills several holes, report the intervals on consecutive rows in increasing
  file order. Swapping intervals across turns can preserve the total while
  changing the apparent value of a rate decision. At A, match the turn
  and sample to an applied or own-rung ACK. A's selective ACK and B's
  delivery of contiguous bytes can legitimately credit different turns.
* `summary.csv` gives the ceilings first. For bandwidth B equal to carrier
  count times bin spacing, the optimistic Shannon bound in bits/s is
  B log2(1 + PEP/noise × 3000/B), using the specified 3 kHz noise reference.
  The initial rung's `raw_bps` bounds that rung alone. A commanded move can
  take the file to a faster rung. The initial rate includes prefix time
  but counts every carrier on every symbol as data, even slots used for
  pilots, training or the descriptor. The mean gives each call equal weight.
  The pooled rate divides all delivered bits by all elapsed seconds.
  Failures contribute zero bits and their full duration. The first lowest
  pooled rate marks the worst cell in this run. Intervals are the central
  95% of 10,000 whole-seed bootstrap draws, using the same indices in each
  arm. A cell with identical outcomes has no observed spread. The last
  columns record geometry, peak, dial offset, relative card clock error,
  radio keying and the timeout rounded to air samples. Different radio
  settings can give identical logs when a call ends before the handshake.

For an A/A check run `hold` twice, then
`python tests/tools/check_call_pair.py HOLD_DIRECTORY REPEAT_DIRECTORY`.
Runs labelled `commands` with the controller off also qualify as repeats.
The checker requires matching settings and compares event
logs byte for byte. It checks the turns, slot counts, receiver decision
times and paired IDs, then recomputes transmitted rung counts and distinct
file bytes from the logs. For each OFDM settlement it checks the descriptor
verdict, member count and last member time at B's exact chirp sample. A
descriptor heard at disconnect or timeout can have no settlement.
Each card takes half the relative clock error, A slow
and B fast for a positive offset. Convert each verdict to the air clock
before taking the later of the two. Check unfinished calls against the
timeout, then the pooled rate and failed airtime against individual calls.

Before measuring the S5b controller, run
`python tests/tools/test_rate_commands.py HOLD_EXE COMMANDS_EXE NEW_DIRECTORY`
on the two builds. The test keeps both sets of logs for inspection. It sends
8 KiB from rung 4 on a strong AWGN path. In at least one paired call the
first different DATA transmission must use the rung requested by B on the
previous turn. A must hear that same ACK, apply it and accept the move.
Check the order on each station's own clock. B must settle the burst before
its ACK ends. A must apply the move before the next chirp, and the new
rung and epoch must reach the air. Require a nonzero call generation at
each station. If hold finishes first, the next DATA on the commands arm
can still prove the move. An ACK without that next transmission cannot.
B must send no rung command in the hold arm. To check existing matched
reports use `--require-command`
in place of `--decisions` below. A short file or a weak link can legitimately
have no move, so run this check on the strong multi-turn case.

In full reports check every ordinary rung request B sends, including
ACKs A misses and turns after the two arms diverge. Match the ACK to
B's earlier settlement by local call and burst. Each decoded descriptor
sets the settled rung, even when it differs from the previous request.
A climb can go up exactly one rung. It needs a matching read rung and
at least one accepted DATA member in that burst, even for a repeated
request. On a lost descriptor the ceiling stays at the last settled rung
in this call, or the agreed starting rung before the first descriptor.
A guessed read cannot raise it. Holds and drops of any depth are legal.

For a paired comparison run
`python tests/tools/paired_calls.py HOLD_DIRECTORY COMMANDS_DIRECTORY NEW_DIRECTORY`.
Match each SNR and seed once, regardless of row order. Require the same
radio, channel, file size, initial rung, deadline and seed block. Event
times can diverge. `pairs.csv` gives commands minus hold in delivered
bits per elapsed second and in elapsed seconds for every seed. A failure
contributes zero rate and its full duration. A faster failure can reduce
elapsed time, so read both measures together with the per-arm failures.
`summary.csv` keeps both policy labels and gives the two means and their
central 95% intervals. Resample the paired differences in seed order with
the same SplitMix64 draws and ranks as the individual arms. Comparing
the two separate intervals would discard the pairing.

The controller summary also gives each arm's pooled bits per second,
failure count and seconds spent on failed calls. A few slow failures can
lower the pooled rate even when the mean call rate rises. For
`pooled_delta_bps`, divide each arm's total delivered bits by its total
elapsed seconds, then subtract hold from commands. For `pooled_low95`
and `pooled_high95`, draw the same whole seeds for both arms and recompute
both ratios on every draw. A draw of all failures has zero rate for that
arm. The receiver comparison uses the same calculation.

For S5b use `pooled_ratio`, the commands pooled rate divided by the hold
pooled rate in that cell. One means parity. Keep the paired mean and
delta beside it. A hold arm that delivered nothing has no ratio, so the
field is blank. Zero commands deliveries against a positive hold rate
give zero. Both arms pay the full duration of every failed call.

The central 95% limits `ratio_low95` and `ratio_high95` take nearest
ranks over paired whole-seed resamples. The ratio calculation keeps the
decimal durations in the call reports as integer multiples of a common
time unit. The last three columns describe the calculation.

* `ratio_method=exact` counts all n^n ordered draws of n pairs. For k
  distinct pairs of delivery and duration outcomes, there are at most
  C(n+k−1,k−1) count vectors. Weight each by the number of draws it
  represents. The table budget is C(19,10) = 92,378 vectors, enough
  for ten entirely distinct pairs. Repeated outcomes can fit larger
  cells. Count constant ratios and all-undefined cases directly.
* `ratio_method=splitmix64` uses the same 10,000 paired draws as the
  delta when that table exceeds budget or the cell exceeds the full
  400-seed acceptance block. This is a sampled interval.
* `ratio_draws` includes the `ratio_undefined` draws that delivered
  nothing in hold. Keep that mass in both ranks. Place it first for
  the lower limit and last for the upper limit. A rank inside that
  mass gives zero below or `inf` above, never evidence of a win.

If either arm reports file verdicts, verify both arms against their event
logs before comparing. A claimed delivery needs both station verdicts.
Recompute airtime on the air clock, including failed calls. Older compact
tables without file verdicts lack these checks.

Append `--decisions` to that command to read the per-call event logs.
`decisions.csv` gives two rows per difference, with the arm, source log,
local IDs, DATA and descriptor rungs, ACK sent and heard, re-cut, newly
received and acknowledged file ranges and the whole-call outcome. Compare
the common sequence of DATA transmissions, ignoring local counter values.
For the same DATA, `change` lists the differing response records. An ACK
can differ on the air and be missed by both senders. Keep comparing while
the same slots go out at the same times. A `data_sent` or `member` change
marks the first different transmission, including one arm stopping. Show
the records at that boundary and stop pairing turns. Later events can see
different fades. If only the final bytes or duration differ, the rows say
`outcome_only`. Unpaired detections stay in the original logs. These rows
locate differences. They cannot by themselves establish causation.

Compare receiver builds with
`python tests/tools/compare_receivers.py BASELINE_DIR CANDIDATE_DIR NEW_DIR`.
Use `hold` on each, with at least eight matched seeds per cell. Check the
logs before reporting the change from baseline to candidate. In each paired
draw recompute both pooled rates from all the drawn bits and seconds,
including failed calls. The per-seed and cell reports give attempts and
rescues by arm. Older reports leave missing counts blank. For a decoder
feedback trial add `--require-reread`. The baseline must have no retries,
even in a burst cut short by the deadline. The candidate must have at
least one attempt in a settled burst across the run. Zero rescues is a
valid result.

## station_live

One `StationCore`, Threads, on a real sound card and a VOX-keyed radio: a v2 CONNECT on the air.
It prints the station's events (with each frame's SNR and CFO readings) as they come.

```
station_live --list
station_live --me VE2ABC [--call W1AW] [--capture NAME] [--playback NAME] [--seconds 120]
             [--take-calls 0|1] [--peak 0.5] [--vox-attack-ms 30] [--vox-hang-ms 500]
             [--rx-recovery-ms 20] [--input-latency-ms M] [--output-latency-ms M]
station_live --self-test
```

- **Checked before any device opens.** An unknown, repeated or valueless option, a number that
  does not parse whole or lies outside its range, a VOX hang plus recovery past the wire's
  2550 ms, or latencies that would answer later than the protocol's envelope
  (`engine::withinAnswerEnvelope`) exit 2. A device name must be exact or held by one device
  only.
- **Answering is opt-in:** the station answers a call only with `--take-calls 1`.
- **Latency.** Unset, each latency is the card's buffering (3 periods of 10 ms): an estimate.
  The radio's own (its IF filter, its USB codec) is unknown to the station, as on any rig, and
  the protocol's guard absorbs it.
- **A deaf receiver ends the run.** A lost card period or a dropped sample is terminal (the
  receiver never hears again): the tool says so the moment its poll sees it, then ends as below
  and exits 1.
- **The end.** It stops answering (`StationCore::takeCalls(false)`), hangs up, and waits up to
  20 s for the station to settle (`StationCore::settled()`): every command carried out, nothing
  left to send that can still go on the air (a call that was up has had its Disconnect; an
  answerer's hang-up holds one that never keys, link.md, Close), and the card past the radio's
  last release plus the output latency, so the last frame has left the card before it stops. It
  reports whether it ended cleanly, the card's bad periods and the receiver's dropped samples,
  and exits 0 only when all three are clean.
- **Limits** are checked in samples as the station will use them: a VOX hang and recovery that
  sum to 2550 ms can round to one sample over.
- **In CI** (no sound card): `--self-test`, the command line's checks.

## sync_cost

The paired trial measures the cost of finding one OFDM frame after a dual chirp.
Each seed fixes the 2592-cell frame, path and noise draws. Both arms run
`rx::OfdmFrameReader` on a single analytic recording, with the same code, LTS probe,
retry policy, fixed FFT placement and pilot residuals. Only acquisition differs.

- The transmitter renders `tx::ofdmKeyDown` at unit peak, including the band filter.
  The simulator applies Watterson fading or a constant path, the dial, receiver
  noise and recording clock. The model omits PA compression.
- The independent variable is PEP over noise in 3 kHz. Data Es/N0 uses the filtered
  job's coherent data power before fading. For FFT length N, K carriers and real
  noise deviation σ, a unit-RMS reference has analytic power 2N²/K per bin and the
  noise has power 4Nσ². Multiply their ratio by the coherent power relative to that
  reference from `tx::dataCellPowers`. The conversion depends on the payload.
- The acquired arm takes the strongest dual chirp without looking at the truth and
  assumes a cold clock. For sweep spacing D, duration T and card ratio ρ, the
  first-order timing error at the first LTS is `-(1.5 D - T/2) (ρ - 1)` plus lock
  error. The handed arm gets the first path's origin, stride scaled by ρ and dial
  divided by ρ. Delays before the recording card scale with ρ. The receiver analytic
  filter's delay is in receiver samples.
- Both arms check CRC-32C with `wire::dataKey` for a fixed synthetic call. Only the
  scorer compares accepted bytes with truth. A correct block succeeds even with the
  wrong order. A different accepted block costs one failure. Otherwise no detection
  is a miss, a wrong order or a timing error beyond one receive-clock CP is a wrong
  lock, and the remaining refusals are decode failures. At most one event within
  that CP belongs to the transmission. Count the other events separately.

Run one rung at a list of distinct PEP levels. For example

```
sync_cost --rung 13 --geometry wide --order down-up --fading good --snr-db 22,27,32 --seed 2001 --frames 200 --tx-clip 2.1,4 --outcomes good.csv
```

- Select `--geometry wide|narrow`, `--order down-up|up-down` and
  `--fading good|moderate|poor|awgn`. The first choice in each list is the default.
  The default dial is +7.3 Hz (range ±100), clock offset 0 ppm (±200), first seed 1
  and count 200. Use `--dial-hz`, `--clock-ppm`, `--seed` and `--frames` to vary them.
- Give the clip ratio and integer passes with `--tx-clip ratio,passes` for unit data
  gain or use `--tx-clip off` for zero passes. Both paths apply the same band filter.
- Levels run in ascending order with the same consecutive seeds at every level.
  Average data Es/N0 in linear units. The two rows give each arm's correct blocks
  over transmissions and its extra events. `--outcomes FILE` appends one line per
  transmission with the resolved CP and FFT advance, both dispositions, order errors, attempts
  and retries. An incompatible header or missing final newline is refused.
- Exit 0 for a completed sweep or `--self-test`, 2 for invalid arguments and 1
  for an execution or output failure.

### Interpreting the paired sweep

For each arm fit increasing success probability by pooling adjacent violations. With
equal trial counts per level, the binomial maximum likelihood estimate on a pooled
block is its mean. Interpolate linearly in dB. A flat half-success block gives an
interval. An endpoint with no bracket leaves a bound open to infinity. The shift
interval is acquired minus handed, subtracting opposite endpoints.

Resample whole seed histories 10,000 times with the same indices at every SNR and
in both arms. Use the 500th smallest lower endpoint and 9,500th smallest upper
endpoint, including infinities, as separate one-sided 95% bounds L and U. Dropping
out-of-range crossings would condition the result on the measurement grid. At the
handed 10% FER crossing, report acquired FER over the same fitted SNR interval.

Resampling cannot resolve a transition inside an unmeasured SNR gap. Retain the
last level strictly below 50% fitted success and the first strictly above it.
An exact 50% observation can hide a longer plateau. It contributes to the fit
and bootstrap, while its strict neighbours define the grid bracket. A missing
neighbour leaves an open end. Subtract the handed bracket from the acquired
one to obtain [a, b]. For interpolated shift [s, t], the limits used for the
budget are `L + (a - s)` and `U + (b - t)`. Each adds only the unresolved grid
distance to the corresponding sampling bound.

On Good, Moderate and Poor with at least 200 frames per point and both crossings
bracketed, pass if the upper limit is at most +0.5 dB and fail if the lower
limit exceeds it. Otherwise refine between the reported levels, or extend the
sweep for an open end. A 0.1 dB grid at each crossing adds at most 0.2 dB per
side. More seeds can narrow sampling uncertainty. AWGN and sweeps with fewer
than 200 frames per point are report-only.

Each arm counts a retry as another FEC attempt on the same transmission. Report
wrong CRC accepts separately, including the subset on retries. CPU ms per frame
averages process CPU over all transmissions, including misses. The acquired arm
includes the chirp search. Both include their frame-reader calls. The shared
simulation, truth scoring, bootstrap and file I/O are excluded. This is an offline
CPU measurement. Use many frames to average timer quantization.

### High-SNR acquisition floor

A delayed lock can keep losing frames even after noise stops limiting the
handed arm. Check that failure mode separately from the 50% crossing.
Include 48 dB PEP in the sweep on wideband rungs 9 and 13 for Good, Moderate
and Poor. Run each chirp order separately with the same list of independent
seeds. Each order has its own verdict. For example

```
sync_cost --rung 13 --geometry wide --order up-down --fading poor --snr-db 48 --seed 2001 --frames 400 --tx-clip 2.1,4
```

The floor uses the first 400 seeds in ascending order at exactly 48 dB.
The report identifies their inclusive range. Larger sweeps still use every
frame for the crossing and CSV. An omitted level, fewer than 400 frames,
a different geometry, rung or channel, or any handed error in the prefix
leaves the floor unjudged. A one-level run can judge the floor alone.
The tool never adds a level or selects one by observed FER.

For n paired transmissions count k where the handed arm succeeds and
acquisition fails. A shared failure contributes only to the handed error
count. Acquired-only successes cannot cancel losses. Use the raw pairs
before the monotone fit, counting each transmission once across retries.
If every handed block decodes, k/n is the observed excess frame loss
from acquisition. Limit its one-sided 95% Clopper-Pearson upper bound to
2% to bound the corresponding goodput loss at this rung. This bound is per
order and cell.

For k < n the upper endpoint p solves `Pr[Binomial(n,p) <= k] = 0.05`.
At zero losses it is `1 - 0.05^(1/n)`, and at n losses it is 1. With
400 seeds three losses give 1.927% (pass) and four give 2.274% (fail).
Report the endpoint even on a short measured sample. The floor and the
+0.5 dB budget must each pass.

### Extra detections and noise exposure

For counting extra detections, associate at most one payload origin within one CP
of truth on the receive clock, preferring the correct order. The reader always
takes the strongest candidate. Count all wrong-order detections in the CP, even
an associated winner. A companion is an extra chirp start within one receive-clock
sweep spacing plus one CP of the sent start. Undo the two nominal spacings used by
acquisition before comparing starts. Tag reversed order, starts one spacing early
or late within a CP, and absolute CFO errors in the observed 33 to 43 Hz band.
Tags may overlap. These diagnostics never select or reject a candidate.

Use `--noise-seconds N` for a separate continuous Gaussian exposure after the
sweep (0 skips it, 108000 covers the 30 hours in [sync.md](sync.md)). Each run
uses the noise-only substream of the first seed. Reusing that seed repeats the
audio. Count chirp starts only inside the exposure, with a full detector report
lag of fresh noise on both sides. The nominal setting of one sweep per hour
controls the threshold. The operational budget is one false pair per hour per
geometry. Report up and down clusters separately. For zero pairs in t hours the
one-sided 95% Poisson upper rate is −ln(0.05)/t. This stationary noise model
excludes interference and impulsive noise.

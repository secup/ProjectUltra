# tools

## Purpose

Measurement harnesses on the modem's own modules: they transmit with `tx`, receive with `rx` and
simulate with `sim`, and never hold a private copy of any of them (SPEC, tools). Each is one
executable under `tools/`, built with the modules.

## Statistics

The short-call study uses one-sided limits from `tools/sweep_common/sweep_statistics.py`.
`clopper_pearson_upper` bounds false key-downs (Q1) and deliveries lost with the short call (Q4).
`clopper_pearson_lower` bounds decode rates at the chosen code (Q3) and on the first burst (Q5).
Q2 uses `tango_paired_upper` for frame 3 success minus signature success on the same seeds.
For Q4, pass one difference in capped delivery time per seed (short minus full) to
`stratified_paired_interval`. It resamples within each cell and weights cells equally. Q4 requires
the central 95 % interval's `high_975` below zero. The separate `upper_95` is one-sided.
Compare all limits before rounding. `ack_probe` and `ofdm_fer` report two-sided Wilson limits
from `sweep::wilson`.

### Running the short-call validation

Use one phase at a time on the study host after the preceding questions pass.
The runner executes the supplied `transfer_sweep` binary. Its self-tests use
constructed rows and launch no simulator.

```text
python3 -I -B tools/sweep_common/short_run.py --phase PHASE --tool BINARY
    --out NEW_DIRECTORY --commit FULL_GIT_SHA --state FIRST_BOOTSTRAP_SEED [--jobs N]
```

| Phase | First stream | Required `--state` | What runs |
| --- | ---: | ---: | --- |
| `messages` | 1080000 | 1093000 | Q3 and Q4 with the current constants |
| `after_gap` | 1084000 | 1093025 | The same questions after a code-gap refit |
| `bursts` | 1086000 | 1093050 | Q5 with the selected code gap |
| `after_margin` | 1089000 | 1093054 | Reserved for replay of the original protocol |

Each invocation uses a new directory. Save the full commit used for the build.
The runner records that identifier, the binary's SHA-256, the phase, the worker
limit and the first bootstrap seed in `build.json`. Both commands require the value
in the table. Reserve 25 consecutive seeds per message phase and four per burst
phase even if an earlier phase is skipped.

- For the 256-byte message, take 20 seeds per cell in protocol order and
  both arms on each seed. Draw the extra short-only trials for question 3 in
  batches no larger than the smallest outstanding count in the selected
  channel. Even if every trial supplies a 224, the choice of cell cannot
  change before the last trial in that batch. Score question 4 on the
  original grid only after question 3 passes.
- For 4096 bytes, visit the eligible cells repeatedly in table order.
  A pending pair may supply one qualifying burst. Stop scheduling when
  assigning the next seed would depend on the outcome of any pending pair.
  Count eligible bursts even when they fail to decode. The shared connect pick
  has no separate margin to fit. End the burst study at `bursts`.

Before each batch, append the plan to `manifest.csv` and the argument lists
to `commands.jsonl`. Each command owns one output CSV and log. The job limit
covers concurrent commands and their internal workers together. Check the
batch against the plan before using its results to choose another seed.
After the last batch, reread all the tables and check the whole manifest
before saving `report.txt`. A failed command or an incomplete table prevents
the report. Preserve the partial directory for investigation. Exit 0 means
the report is valid. Read each question's verdict before proceeding.
The runner never chooses new constants or starts the next phase.

### Short-call outcomes

`python3 -I -B tools/sweep_common/short_call.py --state N --manifest PLAN FILE...` reads one study phase at a
time. Both commands use the same scoring code. The manifest's seeds determine
the phase. The reader rejects unregistered seeds, mixed phases and file sizes
inconsistent with the phase. It replays the planner from the saved observations.
The cells, seeds and stopping point must agree with the plan even when the supplied
manifest and tables agree with each other.
In a message phase it scores question 4
only when question 3 passes. A replay of `after_margin` reports both question 4
delivery and question 5 coverage, even if one fails. Use the same starting state
as the original run to reproduce its intervals.

Keep fit and validation separate. The report gives an explicit
`PASS`, `FAIL` or `INCONCLUSIVE` for each. Exit 0 means a valid report, 1 invalid input and 2 bad
usage. Save the starting state and stream map with it. Each interval takes the next state from N,
in printed order (Q4 protocol cell order, primary, then channel in AWGN, Good, Moderate, Poor order).
Within each cell, sort seeds numerically before resampling whole seeds. The report gives the
paired mean and central 95 % interval, experimental minus full.

Write PLAN from the planned runs before launching them. Each line assigns consecutive
seeds to one cell. A main run needs both arms (`00+11`, `00+10` or `00+01`), a Q3
top-up only `11`. Contention needs calls 0 and 1. Other trials have just call 0.
Use one row per seed when the cell changes between seeds. For example, this synthetic
plan covers three ordinary trials, one contention trial and one extra Q3 trial.

```csv
file_bytes,cell,start,count,arms,calls
256,awgn_0,3,3,00+11,1
256,twocalls_awgn_0,6,1,00+11,2
256,topup_awgn_0,8,1,11,1
```

Each seed occurs in one range only. Before any verdict the reader matches every planned
arm and call exactly once and refuses unplanned outcomes. Preserve the original plan even
if a worker fails. Regenerating it from the results would hide missing trials.

The `transfer_sweep --outcomes FILE` contract is one CSV row per call per run, LF, append,
a header on a new file and exit 4 on a foreign header. The header is:

```csv
run,file_bytes,cell,channel,snr_db,dial_hz,clock_ppm,keying,caller_short,callee_short,contention,seed,call,delivered,time_s,fallback,short_done,same_setup,caller_identified,reached_intended,delivered_once,early_filesent,idle_60s,unintended_bytes,false_filesent,ident_rekeys,retries,airtime_caller_s,airtime_callee_s,f3_reading,f3_named,f3_sent,f3_decoded,f4_reading,f4_named,f4_sent,f4_decoded,burst1_rung,burst1_named,burst1_decoded,forced_f3_chirp,forced_f4_chirp,f3_chirp_reading,f3_chirp,f3_keyed_at,f4_chirp_reading,f4_chirp,f4_keyed_at
```

Pair on `file_bytes` (256 for Q3/Q4, 4096 for Q5), cell, seed and call. Each seed belongs to
one trial across files. Both arms share it, as do calls 0 and 1 in contention. Within each arm,
the two calls must share a `run` ID because they used the same simulated air. The full and
experimental arms may have different run IDs.
The full arm uses 00. The experiment uses 11 except for `mixed10_awgn_0` and `mixed01_awgn_0`
(caller then callee). The other primary cells
are `awgn_{m12,m6,0,10}`, `good_{m8,0,10}`, `moderate_{0,10}`, `poor_10` and
`{vox,dial}_{awgn,good}_0`. Dial means 7.3 Hz and 100 ppm. Keying is `ptt` except for `vox`.
Contention is `none` or one of `crossed`, `two_callers`, `two_calls`, `shared_hash`. Its cells
use the mode without underscores followed by `_{awgn,good}_0`.

- **Q3** takes the first 60 named 224 frames per channel and direction (3 or 4) in Q4
  table order, then seed and call order. Include both short calls in contention cells.
  Record bit information, named and sent codes (224 or 336) and the decode flag for each
  frame. Leave all four empty for an absent frame. A different
  code sent counts as a miss. After the main runs, `topup_<cell>` feeds both directions for Q3
  alone, up to 1,000 extra runs total. At least 59 must decode.
  Once all eligible cells have 20 main runs each, the reader checks each extra seed in order.
  Fill AWGN, Good, Moderate and Poor in that order. In the first channel still short, sum the
  named 224 counts for the directions still below 60. Use the cell with the highest sum, taking
  the first in Q4 protocol order on a tie. Rank only two-station cells with both ends
  trying short calls. Use their original 20 short-arm runs, including runs with no frame.
  Reconsider the choice when a direction fills. The reader refuses an incomplete main
  grid, a wrong source or a surplus run.
- **Q4** needs 20 paired seeds in every cell. `delivered` includes all the first-message checks
  from setup through idle. `time_s` runs from call placement to the caller's FileSent on air,
  empty on failure. Reject deliveries after 300 s. Charge failures 300 s. Report losses against full,
  unsafe outcomes (unintended bytes or false FileSent), fallback count and mean paired cost
  in seconds on fallback. Each arm reports failures, total keyed seconds per station, retries and
  Ident re-keys. Unsafe outcomes fail in every cell. Only losses in the 16 two-station
  cells fail. Report each contention call separately, average both times within seed and
  exclude contention from the primary interval. Read times in whole milliseconds. Time
  and goodput use exact fractions through resampling and ranking. An upper limit of zero
  fails the speed test.
- **Q5** needs 92 decodes in the first 100 eligible first bursts per channel, in seed order.
  Only a completed short exchange without fallback at a named rung qualifies. Leave the three
  burst fields empty for an absent burst. A delivered file after a completed short exchange
  requires all three fields for either file size. When present, the rung must be in 1 to 31
  and `burst1_named` must match `short_done`. Only 4,096-byte transfers enter Q5. Goodput includes every transfer (32,768 bits divided by elapsed
  seconds from call start, zero on failure). Its paired difference weights each two-station cell
  in the channel equally. Both stations must try short calls in the experimental
  arm. The two mixed cells are excluded from Q5.

## frame_probe

Known robust frames over an analog path, real or simulated, without any protocol: both ends draw
the same plan, so the reader knows every frame that was sent.

- **The plan** (`tools/frame_probe/plan.hpp`) sends the long spread frame (320/1344)
  and the short one (160/672) in each round. Both ends must use the same plan version.
  There are 2 s of silence at each end and 1 s between frames by default. Five rounds
  take 71.293 s. Captures of the older six-shape plan need a reader from that build.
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
  (the dial), so the readings show what a mis-set level delivers. Measured with the retired six-shape plan (AWGN, 5 repeats,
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
3. Read the IONOS input peak V in mV p-p during the first long spread frame. With the
   default lead, the frame starts at 2.000 s and ends at 9.365 s. The chirp has gaps
   between sweeps. Use the peak reading over the frame.
   - With firmware 2.06 use `INPUT_MVPP_MAXHOLD` (`STATUS`).
   - With older firmware read the front panel's `Lvl` by eye and record that method.
4. `frame_probe read --in capture.wav --ionos-dial-db D --ionos-input-mvpp V`.

The IONOS's dial is the S:N of a 1000 mV p-p sine over its fixed noise floor, so the channel SNR
on our scale (PEP over the noise in 3 kHz) is `D + 20 log10(V / 1000) - 1.29` dB whatever the
waveform; `read` prints its readings against that. Then `frame_probe sim --snr-db` at the same
SNR gives the simulator's prediction: the decoded counts, the SNR and the CFO should agree, and
where they do not, the simulator (or the reading) is what is wrong.

The 2026-12-13 measurements below used the retired six-shape plan. The IONOS selected
MPG 20, CCIR Good, with two paths 0.5 ms apart. Without serial control, the measured
level set the SNR.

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
command line. `--ack` picks the ACK's shape from tx's table: `full` (the default) is every rung's
today, `short` tx's study shape (`tx::shortAckShape`, admitted on no rung); the rows give its coded
bits.

```
ack_probe fer --snr-db -13[,-12,...] [--fading awgn|good|moderate|poor] [--dial-hz 37]
              [--cfo-error-hz 0] [--window-s 1.5] [--place-s S] [--ack full|short]
              [--trials 400] [--seed 1] [--jobs 1] [--require-all 0|1] [--misses 0|1]
              [--band wide|narrow] [--if-filter LOW,HIGH[,SKIRT[,TILT]]]
ack_probe noise [--trials 20000] [--mismatched-ack-db S] [same channel options] [--seed 1]
                [--jobs 1]
ack_probe self-test
```

- **`fer`**: per SNR, ACKs at uniform starts over the window (after half a second of the channel's
  noise), decoded under the genie acceptance (the sent block): one markdown row with the FER and
  its 95 % Wilson interval, the decoded ACKs' worst start error, the share of them decided early,
  their latency (the end of the push the event came in, less the ACK's last sample, as heard:
  median / max, ms) and the decodes per window. The receiver is fed in 10 ms periods, as a sound
  card delivers. The window is told the dial plus `--cfo-error-hz` (link's tracking error).
  `--place-s S` puts every ACK S seconds into the window instead (0: the most search room after
  it; the window's length: none). `--require-all 1` exits 3 when any trial failed. `--misses 1`
  prints a line per failed trial: its seed, its start in the window and the room after it
  (samples), the event's timing error (samples and symbols), its sync statistic, decodes and path.
- **`noise`**: the channel's noise alone over the window. The acceptance refuses every block, so
  the decoder offers each iteration's decisions, as it would against a check that never matches.
  wire's check (`wire::ackAccepts`) accepts a block under key k exactly when `wire::crc24` of its
  content XOR its stored CRC equals k's low 24 bits: that XOR is the block's accepting seed. A
  window whose blocks have D distinct seeds is accepted under exactly D of the 2^b keys of a b-bit
  check, so its false acceptance averaged over the keys is D / 2^b, with no independence assumed.
  The table gives the windows' mean and standard error for b = 6, 8, 10 and 24, the last being
  the false ACK per turn. Also the windows that offered a block, the candidates per window (mean,
  distinct, most), the decodes per window (mean, most) and the window's best sync statistic
  (median, p99, p99.9, max). A window must give exactly one event, else the run stops.
  `--mismatched-ack-db S` puts another call's ACK in the window at S dB (a random block, placed as
  `fer` places one, refused like every other): the same accounting with an ACK on the air that is
  not this call's.
- **`self-test`**: the trial runner (a thread that fails to start leaves the others joined and is
  reported; a trial's exception is reported; one job and two agree in order; workers that cannot
  be stored are reported before any starts: room for them is taken first, since a joinable thread
  destroyed while unwinding would end the process), the estimator
  against wire (a block `wire::sealAck` sealed under a key gives that key's seed, and
  `wire::ackAccepts` takes it under that seed alone), distinct seeds among repeated blocks, and D
  seeds accepting under exactly D of the 2^8 keys, by brute force over 200 windows.
- A malformed command line exits 2.
- **In CI**: four ACKs at 0 dB on Good all decode over two jobs, and two at the window's first
  start; the noise mode over four windows, and over two with another call's ACK at 10 dB; the
  self-test; a misspelled option, noise given an SNR and an ACK placed past the window, refused.

## ofdm_fer

The OFDM data frame's frame error rate through the modem's own OFDM receiver (`tools/ofdm_fer`),
the M4 gate's measurement (SPEC, M4): random information, fec's turbo encode, phy's modulator,
sim's path and receiver, then phy's front end, LTS reading, channel estimate and soft bits into
fec's decode, judged against the sent information. Frame f of a point runs on seed + f, whatever
`--jobs` (threads).

```
ofdm_fer --rung 4[,5,...] --snr-db S[,S...] [--fading awgn|good|moderate|poor]
         [--geometry wide|narrow] [--prior chosen|design|channel] [--pilot-spacing 0]
         [--noise truth|full|read|flat|residual] [--estimate read|truth|oracle|redecode|resoft]
         [--if-filter LOW,HIGH[,SKIRT[,TILT]]]
         [--frames 200] [--seed 1] [--jobs 1] [--dial-hz 7.3] [--require-fer F]
         [--outcomes FILE] [--advance A] [--lock-error E] [--tx-clip C|station]
         [--frame-cells N] [--cp N] [--clock-ppm P] [--observations N]
         [--extrinsic-scale A] [--reliability FILE]
```

- `--estimate` sets the channel estimate the decoder is handed (`ofdm_fer/decode.hpp`,
  `genie.hpp`). `read` (the default) is the receiver's own. `truth` is the channel itself, its error 0: the
  path's taps over each symbol's FFT window, times what every frame meets (the transmitter's
  linear gain, the filters, the dial's and the grid's phase), learned per carrier from 16
  noiseless frames of other payloads. It is the ceiling of every channel estimate, with
  `--tx-clip` too: the transmitter's distortion and the Doppler's ICI stay noise. `--noise
  truth` tells the soft bits of the noise and the ICI, `--noise full` of the distortion too,
  whichever estimate is handed over, so a pair differs in the channel alone or in the noise alone.
  The gain and the distortion are
  the data cells' alone: peak control gives the pilots back exactly, not the data.
  Both refuse `--clock-ppm`, and a frame so short that a carrier has no data cell. The outcomes key
  is `/est-path`; `/est-truth` was the arm before, read off a noiseless copy of the frame itself, which gave the decoder the clip's distortion as if it were channel: rung 4 as
  the station sends it, AWGN, channel SNR 1 dB, 400 frames from seed 1, 84 decoded against 28.
  `--rx-gain-db` sets the receiver's level under the card's full scale.
  `oracle` is the receiver's estimate with every data cell known (phy's data-aided estimate,
  phy.md): the bound of any data-aided estimate. `redecode` reads a frame that fails once more,
  its own decode's hard decisions re-encoded as known data cells, and counts it decoded when
  either read passes; `resoft` the same with its bits' extrinsic information (fec's posterior
  less the soft bit given, so no cell's observation counts twice) as soft symbols, each cell's
  mean and variance over the constellation. The row's geometry column and the outcomes key (`/est-truth`, ...) name a
  non-default estimate, so its rows never pair with the receiver's as if only the noise differed.
  With `--prior chosen`, each frame selects its prior before any residual noise reading.
  Both reads use the same demapper tables and codec (`FrameDecoder`) for the frame's
  air-bit count. The second estimate takes the first decode's hard or soft data cells.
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
  residual_read,bit_information,carrier_snr_db,chirp_snr_db`: run is the invocation's own id,
  every input as given, the advance as the grid read it, then the frame's reading as rx's
  OfdmDecision gives it: the first read's soft bits' information per coded bit
  (phy::bitInformation) and the LTS meter (`phy::ltsCarrierSnrDb`, rx's one function, empty with
  the pair unheard), both empty for a frame never read, and the chirp's channel SNR always empty (a
  member has no chirp of its own); a header starts a new file), so arms run on the
  same seeds can be compared frame by frame, not only as totals. A file that cannot be opened,
  or holds another header, exits 4 before the table's header and any frame, and is left as it
  was; a write, flush or close that fails exits 4. The header is read through one stream and
  closed before another appends (a stream that reads then writes needs a reposition between, C11
  7.21.5.3; MSVC's runtime dropped the rows without one), in binary, so every platform writes LF.
  `residual_read` is 1 when the residuals covered at least one carrier. `tx` is `phy` without
  `--tx-clip`, else the arm (`plain`, `clipC`, `station`). A file of an older header (before `tx`, before the
  advance and lock error, or before the readings) is refused for appending; `paired_outcomes.py`
  pairs files with the readings and without them alike.
- `--tx-clip C` (0.5..10, tx's supported clip range): the transmitter's frame instead of phy's
  (`tx::ofdmFrameOnAir`: through the OFDM band's in-band filter, its envelope peak the PEP), every
  point run twice on the same seeds, bits and noise: `plain` without peak control, `clipC`
  clipped at C x the envelope RMS (4 passes, data scaled by 1/a). The SNR is then the channel
  SNR, PEP over the noise in 3 kHz (sim.md), not per-carrier Es/N0: the two scales never pair.
  Two more columns: the data cells' coherent Es/N0 as delivered (per carrier, the filter's
  response inside it) and that coherent power over their distortion (data SDR, dB), which decodes
  nothing: the clip's noise, on the data cells alone, where rx's LTS and pilot noise readings do
  not see it. `--tx-clip station`: one arm, `station`, each rung as the station sends it
  (`tx::ofdmAirSettings`: its held clip and limit, the geometry's band, the PEP at
  `limitLevel`), on the same scale: the frames rate's carrier curves and the crossing's shifts are
  fitted on (rate.md, The crossing and the connect pick). `--noise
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
- `tools/ofdm_fer/paired_outcomes.py --arms A B [--by noise|tx] [--state S] [--shift [--fer F] [--max-penalty L] [--exact]] FILE...`
  (or `--fer F [--exact] --joint FILE,FILE[,...]`): two arms of those files
  paired frame by frame, the arms values of the noise column (the default) or of tx (a frame is
  its setting, the other of the two columns, the advance and the lock error included, and its
  seed; a pool holds them fixed too: arms read at another window are other frames, never paired).
  `phy` against a rendered TX is a usage error (exit 2): their SNRs are on different scales.
  - **Resampling** (`tools/sweep_common/sweep_statistics.py`): 10000 draws of a pool's or a
    curve's n seeds with replacement, whole seeds (a seed's frames share bits, channel and noise
    across a run's SNRs and rungs). Each index is a SplitMix64 output mod n, the generator started
    at state S and read draw by draw, so every pool, curve and file of n seeds is resampled by one
    index matrix. S is `--state` (a decimal integer below 2^64), registered by a campaign before
    it runs; the default 68801 is the R1 comparison's (phy.md), and the output names the state.
    Two-sided bounds are the nearest ranks 250 and 9750 of the sorted draws.
  - **Per setting:** both, A only, B only, neither. **Per pool** (geometry, channel, IF filter,
    dial, advance, lock error, prior): the difference in decode rate with a 95 % interval as
    independent pairs and one by seed blocks. An SNR has one spelling (0 and -0, 10 and 10.0 are
    one point: a frame given twice).
  - **`--shift`:** for each curve (a setting without its SNR), each arm's F point (`--fer F`,
    0 < F < 1, default 0.5) over every SNR the files hold for it, so rescue levels and a second
    seed range pool with the first pass. The point is `sweep::crossingDb`'s, mirrored in Python:
    the first point at or under F from the low-SNR side, that point when its FER is F exactly,
    else logit(FER) interpolated between it and the point before, each FER held half a frame inside
    0 and 1. `tools/sweep_common/crossing_cases.csv` pins both on the same curves (CTest
    `sweep_crossing_cases` reads it in C++, `paired_outcomes_self_test` in Python). A curve past
    the grid's edge is a range there ([-inf, lowest] or [highest, +inf]), and a point estimate open
    in the whole sample prints "unresolved (setup limit)", never a number. Printed: B - A, the SNR
    B needs beyond A, and A - B, positive when B needs less (with `--arms fsk16 spread`, positive
    when spread is better). Each draw recomputes both arms; its shift is the range its open
    crossings allow, [A low - B high, A high - B low], infinite on an open side, never dropped:
    A - B's nominal 95 % is rank 250 of the draws' minima and rank 9750 of their maxima, so a
    finite limit an open draw still has is kept and an open side is never given an invented edge.
    The draws not bracketed are counted (the last column). The one-sided 95 % upper bound on
    B - A, the bound tx.md's clip rule reads (A the best clip, B a gentler one), is rank 9500 of
    B - A's maxima: +inf when more than 5 % are open against B. `--max-penalty L` (with
    `--shift`) adds whether that bound is within L dB, compared unrounded.
  - **`--exact`** prints every point and bound unrounded, in the outcomes' one spelling of a
    number: a rule that compares a shift or a bound with a boundary reads these, never the
    2-decimal display (-0.499 shows as -0.50, 0.004 as +0.00). A diagnostic SNR taken from a
    point (the budget cross-checks' S50 and S10) is the exact value rounded to 0.05 dB, halves
    away from zero.
  - **`--joint a.csv,b.csv[,...]`:** one curve a file, the same seeds in each (Good, Moderate and
    Poor of one campaign): each file's A - B and its interval, then their mean, every draw applying
    the same resample of the seeds to all the files; the mean's range in a draw is the files'
    minima summed and their maxima summed, over the files. A file of two curves or other seeds is refused
    (exit 1); `--joint` with files or `--shift` given too is a usage error.
  - Every interval is nominal 95 %, selection-dependent and not simultaneous; the output says so
    under each table, with the resampler's state. `--self-test` checks SplitMix64 against its
    published outputs from state 0 and the pinned stream's first three, a draw's indices, another
    state's draws (75101), a state's spelling, the ranks, a draw's range, open draws on
    each side (rank 250 of the minima keeps -2 over 200 draws at -inf, rank 9750 of the maxima is
    +inf over 300 open draws), the crossing cases, the one-sided bound's convention, `--exact`'s
    spelling and an open point printed as unresolved. Each check was made to fail once (the open
    draws under the rule that took each draw at its end least favourable to B, rank 9751, a wrong
    start and multiplier), and the C++ cases on the crossing before exact hits (the last point's
    and a lone point's hits read +inf).
  The header may end with the two reading columns or not (each file read at its own width).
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
  geometry's own (`phy::pilotSpacing(geometry)`: 8 wideband, 6 at 500 Hz); 1 is refused.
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
- `--if-filter LOW,HIGH[,SKIRT[,TILT]]`: the receiving radio's IF filter, its -6 dB edges in Hz,
  then its skirt in Hz (`transition_hz`, 100 when not given) and its passband tilt in dB
  (`tilt_db`, the gain at the upper edge over the lower, 0 when not given, within
  `sim::kMaxIfTiltDb`), parsed by the tools' one parser (`sweep::parseIfFilter`,
  `tools/sweep_common/if_filter.hpp`, robust_fer's too). The row and the outcomes name it
  `LOW-HIGH Hz`, then ` skirt S Hz` and ` tilt T dB` when given otherwise than the default
  (`sweep::ifFilterText`); the frame is read past its delay. Designed once before any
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
- **CI checks**. QPSK R1/2 at 12 dB on Good decodes all 8 frames over two jobs, with the
  true noise and with the frame's own reading. The parser prints usage and exits 2 for a
  robust rung, a pilot spacing of 1, an unknown noise source, estimate or prior, a fractional
  frame count, a repeated option or an SNR of 500 dB. It also refuses a reversed filter,
  a filter from 0 Hz, one narrower than its skirts or one past the Nyquist frequency.
  Spacings 0, 2 and 32 run. The row reports the geometry's own spacing (8 or 6) or the
  explicit value. One combined case checks that the estimate, observation count, noise,
  prior and spacing keep distinct labels.

## connect_sweep

The M2 gate (SPEC, M2) exercises the full Connect and ConnectAck. Both stations set
`short_attempts` to zero so one caller transmission counts as one Connect attempt. Use
`transfer_sweep --short-attempts` to measure signatures and fallback.

Two whole stations, each a `StationCore` behind its own `sim::VirtualCard`
and radio on `sim::Air`: A calls B, and a call counts **only when both ends are Connected**, each
exactly once, by the timeout. That one predicate (`passed`) makes the count, the connect times,
the failed seeds and `--require`. A run ends when both are connected, when A gives up after its
attempts, or at the timeout; the air never runs past the timeout.

```
connect_sweep --snr-db -12[,-10,...] [--fading awgn|good|moderate|poor] [--dial-hz 0]
              [--clock-ppm 0] [--vox 0|1] [--seeds 5] [--seed 1] [--timeout-s 300] [--require N]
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
  input latency (`VirtualCard::inputLatencySamples`). The card plays position k at air sample k.
  Both ends of `connect_sweep` and `transfer_sweep` use `engine::kSlowestStationDecodeCosts`.
  The OFDM first read sets the event delay (18,144 samples at 48 kHz, 378 ms). It covers a
  first read of every modem. The receiver charges each robust modem its own read and pass
  costs, and OFDM its read and re-read costs, within the station's budget (engine.md, Decode
  costs). The row self-test checks the delay and every cost on CAT and VOX stations.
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
  before two long spread frames can finish (14.5 s), which must not count, and the Good cell under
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
better. Both sweeps build the same stations in `tools/sweep_common`, with the same radios,
cards, keying and decode budgets. A has a file queued
(`StationCore::sendFile`, random bytes from the seed) and calls B (whole calls may swap them:
Paths, below). A run counts **only when it is
delivered**: B took a file equal to A's (`takeFile`), A had it acknowledged (`FileSent`), and
neither end reported `TransferFailed` (nor A `CallFailed`), by the timeout. A handshake failure
ends the run. After connection, wait for A's FileSent or failure and B's FileReceived, failure
or disconnect, then for both ends to hang up (at most `kIdleWithinS`, 60 s, after those verdicts),
bounded by the timeout. The verdicts' times, not the run's end, make every reported time. Use StationCore's public API,
`sendFile`, `takeFile`, `call`, `period` (through `sim::Air`) and `poll`.

```
transfer_sweep --snr-db -10[,-8,...] [--fading awgn|good|moderate|poor] [--dial-hz 0]
               [--clock-ppm 0] [--vox 0|1] [--file-bytes 1024] [--seeds 5] [--seed 1]
               [--timeout-s 1800] [--jobs 1] [--require N]
```

The command line is read as connect_sweep's: an unknown or repeated option, an empty SNR list, a
value that does not parse whole, zero bytes, seeds or jobs, or over 64 jobs exits 2, with a line
naming what it refuses above the usage. Every mode rejects an original file larger than
`link::kMaxFileBytes` before allocating it.

- **The radios.** Each run first names its dial offset, clock offset and keying on stderr. Both
  offsets default to 0, which no pair of radios has: a run standing for one sets them
  (`--dial-hz 7.3 --clock-ppm 100`).
- **Goodput** is the original file's bits over the transfer's start to A's FileSent, on the air: the
  sender's whole transfer, every burst, resend, ACK and turnaround in it. The start is A's Connected
  (v1's gate reported that span; the receiver's first-to-last decode over-reports), or the start of
  A's first DATA key-down when a first burst goes out before that (session.md). The connect time
  ends there too.
  Each end's events are on its own card's clock, converted to the air's (`airSeconds`).
- **The output.** One markdown row per SNR: delivered seeds; goodput median, min and max and the
  transfer's median and max seconds (delivered runs only); the connect time's median; A's
  key-downs (mean over every run: CONNECTs, bursts); B's frames decoded of found per robust modem
  (DQPSK then spread, in phy's table order), every run; B's TransferFailed count; A's ACK windows (answered,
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
  The whole calls' path options (below) have their own.

### The short call study

`docs/study/short_call` runs its questions 3 to 5 here:

```
transfer_sweep ... [--short-attempts C,R] [--contention none|crossed|two_callers|two_calls|shared_hash]
               [--cell NAME] [--outcomes FILE]
```

- **`--short-attempts C,R`** sets `StationSettings::short_attempts`: C for every station that calls,
  R for a station that only answers (its short calls answered need R > 0). Default `0,0`: the full
  Connect alone. An arm is the pair: `1,1` and `0,0`, or a mixed `1,0` / `0,1`.
- **The study passes `--timeout-s 300`,** its horizon (the tool's default, 1800 s, is M3's).
- **`--contention`** (`scene.hpp`) puts more stations on the air, each calling at the air's start
  with its own file (`callFile`: random bytes from the seed, each call its own stream):
  - `crossed`: A and B call each other.
  - `two_callers`: A and C both call B.
  - `two_calls`: A calls B while C calls D.
  - `shared_hash`: A calls B while C calls D, and D has B's 24-bit hash (`N15TJZU`, found by
    search; a test pins it).
  A and C send on the A-to-B path, B and D on the B-to-A path; every station hears every other,
  each pair its own path.
- **`--outcomes FILE`** appends one CSV line per call per seed (`study.hpp`, `kStudyHeader`; a
  header starts a new file, a file of another header is refused and exits 4). The columns:
  - The run: `run` (the run id), `file_bytes`, `cell` (`--cell`), `channel`, `snr_db`, `dial_hz`,
    `clock_ppm`, `keying` (ptt|vox), `caller_short`, `callee_short`, `contention`, `seed`, `call`
    (the scene's call index).
  - Question 4's predicate: `delivered` (all the checks below, and the caller's FileSent). The
    call is the caller's last Connected to the callee (a fallback's full Connect renews it) and the
    callee's Connected at its seq. `same_setup` (those two agree on first rung and short code);
    `caller_identified` (the callee's PeerIdentified for the caller: at or before the first file it
    takes where the short call's stream carries the name, else at or before its first ACK, its
    first FrameSent after Connected that no ControlSent shares); `reached_intended` (the
    callee connected to the caller and no other station did); `delivered_once` (the callee took
    the file exactly once); `early_filesent` (the caller's FileSent before the callee's
    FileReceived, on the air); `idle_60s` (both ends' next Disconnected within 60 s of the caller's
    FileSent); `unintended_bytes` (the file's bytes as any other station took them);
    `false_filesent` (FileSent for a file the callee never took).
  - `time_s`: the caller's FileSent on the air, when delivered (`%.3f`, whole milliseconds).
  - `fallback` (a short attempt was set and a full Connect went out), `short_done` (the caller
    connected through the short exchange), `ident_rekeys` (Idents past the first), `retries`
    (call key-downs past the first), each station's `airtime_*_s` (its card's audio that was not
    silence).
  - Question 3: `f3_*` and `f4_*`, the reading the code was named from (`%.6f` bits per coded
    bit: the callee's read of the call signature for frame 3, the caller's read of the answer for
    frame 4), the code named and sent (air bits) and the decode. Empty when the frame never went.
  - Frames 3 and 4 behind the short chirp: `forced_f3_chirp` and `forced_f4_chirp` are the
    run's `--frame3-chirp` and `--frame4-chirp` (`full` or `short`; empty, rate names it). The
    callee names frame 3's chirp and the caller frame 4's (`engine::StationSettings::named_chirp`
    at that station), so each frame is forced on its own. The options need `--contention none`
    and no `--arm`. `f3_chirp_reading` and `f4_chirp_reading` are the signature's channel SNR the
    chirp was named from (exact). `f3_chirp` and `f4_chirp` are the chirp a decoded frame was
    heard behind (`F` or `S`; empty when not decoded). `f3_keyed_at` and `f4_keyed_at` are the
    frame's first sample on the air, on its sender's clock: the engine's trace of that key-down
    (`KeyedSpan`), the span whose frames end at the frame's `ControlSent`.
  - The earlier comparison behind the short call's rows (the live ones are robust_fer's frame 3
    probe, `rate/chirp_choice.hpp`) took three arms
    over one registered set of calls (`ff`, `ss`, `fs`: frame 3's chirp, then frame 4's),
    reduced by `sweep_common/chirp_rows.py`. It is a paired station comparison: whole stations on
    one path, so the reply gaps, deaf spans, decode holds and codes are the stations' own.
    - Frame 3 pairs `fs` with `ss`, frame 4 pairs `ff` with `fs`. The arms differ in the chirps
      named and in the bits that name them, which is the policy measured. Frame 4's chirp is
      asked for in frame 3 (`ShortConnect::reply_short`), frame 3's in the answer signature, and
      frame 4's own bit names the DATA chirp (`ShortConnectAck::data_short`). So frame 3's word
      differs between `ff` and `fs`, and an answer decoded differently can change what frame 3
      carries. The CSV holds no transmitted words: equal start, code and readings make the
      frames' air alike, not their words identical.
    - A pair counts where both arms sent the frame at one code, keyed it on one sample and read
      the same readings (the code's and the chirp's).
    - Every arm holds exactly the registered trials (`--block SNR FIRST_SEED COUNT`,
      `--channels`), and every trial of every arm one set of radio settings, which the report
      prints: the cells carry none of them. Within an arm a trial (channel, seed, call) appears
      once, its numbers parsed, so a seed reused at another SNR or label is refused. A row the
      study cannot write is refused: its width; an absent frame with any column filled; on a sent
      one, its codes named and sent, its decode flag, finite readings, a key-down start and the
      chirp heard when decoded; a frame 4 after a lost frame 3. Bins are exact in the reading's
      binary value.
    - A cell (frame, code, channel, 3 dB bin of the chirp reading, [b - 1.5, b + 1.5)) is bounded
      by the exact one-sided 95 % Clopper-Pearson upper limit on its Full-only share. P(Full) -
      P(Short) is at most P(Full only), so the bound is conservative. Assumed, not tested: the
      extra loss does not rise with the reading, so a bin's bound holds above the bin.
    - Each code is tested by a fixed-sequence walk. It starts from the highest bin where every
      registered series (both frames x every channel) has 40 pairs and goes down while every
      series' cell there has 40 pairs and a bound, rounded up to 1e-4, under the edge (0.82 s /
      30 s). The first bin that fails ends it. That the extra loss does not rise with the reading
      is an assumption, not something the walk tests.
    - The code stays Full if a series has no supported bin, no bin is common to every series,
      nothing passes, or any populated cell at or above the lowest passed bin (thin ones too) has
      its exact lower limit at or above the edge.
    - A passing code's row is one point: from the lowest passed bin's upper edge, a price floor,
      the largest of the passed bounds and of the veto cells' lower limits, rounded up (not a loss
      estimate). At any one retry the row says Short only where the walk and the veto at that
      retry's edge would both pass.
    - The error is a nominal 5 % per code at a fixed edge, provided the component tests stay valid
      conditional on the support map (a frame-3 loss in `fs` can thin a frame-4 cell). Nothing
      holds over every retry at once, or above the measured readings.
    - The rows are live (`rate.md`, the short chirp's rows) since whole calls with both frames Short
      together agreed with them on independent seeds. The A/B's records keep every activation's
      signature reading and the chirp of the frames that decoded, not a lost frame's keyed chirp nor
      the retry cost and the bound behind the choice. The reading is
      kept since the matrix's highest configured SNR is not the largest reading it observes.
  - The ordinary study population refuses a forced row (sweep_common's `short_call.py`), and it
    reads the 40 columns before these as well.
  - Question 5, from the caller's record: its first key-down carrying DATA after its Connected
    (`FrameSent::data_frames` > 0), or before it where the call opened with a first burst.
    `burst1_rung` is that burst's own rung, recorded for a call that never connected too. The short-call study sets `TransferCell::first_rung` to its default
    of 1 in both arms. Thus `burst1_named` identifies a completed short exchange, even with
    a forced rung. To test automatic selection both peers must leave the choice open.
    `burst1_decoded` records whether the callee decoded as many DATA members as the burst
    carried, repeats included. Count members that started on the air between the caller's
    Connected and that key-down's end (sync start less the card's input latency, on its
    clock). Each member counts so a repeat cannot hide a lost copy. A burst the callee
    never found counts as a miss. Leave all three fields empty if the caller sent none.
- **Tests.** `test_transfer_sweep` scores hand-made event logs: a clean short call passes every
  check with frames 3 and 4 read as above; a full Connect's proof before Connected counts; a
  proof after the file (after the first ACK, with a separate Ident), another station's copy or
  Connected, a FileSent for a file never taken, a fallback's retries and re-keyed Idents, a first
  burst the callee never found and a hang-up past 60 s each fail what they should; a fallback's
  renewed setup pairs by seq. The scene callsigns hash apart but the shared one.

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
- **Ceilings** (SPEC): the first two rungs carry 480 information bits in 10.24 and 5.12 s
  respectively. Their rates before overhead are 46.875 and 93.75 bps. Shannon's limit in 3 kHz at the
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

### Whole calls

For the S5 comparison add `--arm hold|commands --rung N|auto --out DIRECTORY` to
`transfer_sweep`. Use a fresh directory for each arm, built separately. A numeric `--rung`
sets the first DATA rung at both stations. Choose the same code in both arms, including
1–3 for starts on a robust waveform before an upward crossing. A fixed start appears in
`summary.csv` as `initial_rung`. Later turns may change rung by command or sender recovery.
`--rung auto` leaves the first rung to the answerer's connect pick (`data_rung` kNoRung).
Its `initial_rung` is auto and `raw_bps` stays blank. In either case, read the caller's
first `data_sent` for the actual first transmission. The receiver's `settled_rungs` can
begin later and a histogram gives no ordering.
Each arm measures one call between two stations. On auto, both handshakes use the request's
chirp reading for the first DATA rung. A failed short attempt and its full Connect
belong to the same call, so both count toward `elapsed_s`. Contention scenes stay in the
short-call study. With `--arm`, keep `--contention none`.

Use `--short-attempts 1,1` for the station defaults, `1,0` for a caller trying a peer that
only answers a full Connect, or `0,0` for the sweep default. The numbers are by role even
when B calls A. The summary records them as `caller_short` and `callee_short`. In `calls.csv`,
`short_done` means the caller connected on the short exchange. `fallback` means a caller
with short attempts keyed a full Connect, whether or not that connected. A timeout before
either event leaves both zero. These are the short-call study's own observations.
For short messages report the time from dialing through both verdicts (`elapsed_s`) as well
as the sender's `transfer_s`, which leaves out setup. Keep failures in the denominator.
Paired arms must have the same attempt settings. A report without either count or either
outcome comes from a sweep that accepts long calls only.

With no script, `hold` sends no receiver commands. The sender still steps
down after two unheard turns. `commands` runs the receiver's controller on S5a's provisional
policy (`engine::ofdmRatePolicy`, data_geometry.hpp; rate.md, S5a before the calibration), and
`summary.csv`'s policy column says `provisional`. Rung 4 is the OFDM floor, so the A/A check
starts there. `--geometry narrow` runs the
call at 500 Hz, both stations on that band; add `--if-filter 1250,1750`, the filter a 500 Hz
station receives through (both receivers'). The records' `geometry` names the band, then the filter. Use at
least five seeds, default 1001–1005. Keep tuning and acceptance runs
disjoint. The tool records the first seed and count and refuses any
overlap with the reserved 54201–55400 or wrap past the last 64-bit seed.
Jobs default to half the logical cores, at least one and at most 64.
Each worker owns a pair of stations.

For the switch-cost experiment in rate.md, `--arm hold --wish 1:5,3:4`
asks the file receiver for rung 5 on the first settled OFDM burst and
rung 4 on the third. The burst numbers start at one and strictly increase.
The engine checks the list and accepts only OFDM data rungs. The controller
stays off. The link still decides whether to take a request and how to send
it. A script with `--arm commands` is refused. The summary policy is
`scripted 1:5 3:4` here, or `no_receiver_commands` for hold with no script.
This records the requested interventions. Evidence that a request took
effect must come from the call trace.

* `CELL-SEED.csv`, written only with `--timeline 1` (a sweep writes no file per call unless
  asked), contains the station events in poll order, on each card's
  own sample clock. The sweep records them between calls to the simulator
  and writes the file after the call. `check_call_pair.py` checks them when both arms have them. In a `station_only` trace each key-down
  has one row. Count both `sent` (control or ACK) and `data_sent` (one DATA
  burst, however many frames it carries). The latter gives the transmitted
  rung. A `descriptor` row gives the rung the receiver decoded independently.
  A lost descriptor and all other events leave the rung blank. A public ACK
  verdict alone cannot establish a command or a byte range.
* `readings.csv`, written only with `--readings 1`: one row for each OFDM DATA member that left a
  reading in a burst whose descriptor was read. It gives the burst's rung, the member's slot,
  whether it is the burst's last, whether it decoded alone (no copy joined) and its equivalent SNR
  in dB at every OFDM rung of the call's band, what the rate controller weighs.
  `tools/fit_rung_curves.py run SWEEP DIR [--band narrow]` makes the held calls with it and
  `fit DIR...` prints the tables of `src/rate/ofdm_anchors.hpp`. A burst's last member is left out
  of the fit: it may be decoded with its copies at once, so whether it decodes alone is never tried.
  At 500 Hz a burst has two members, so those curves are its first member's.
* `calls.csv` lists the zero-based cell index, SNR, seed, elapsed time,
  connect time when known, `transfer_s` (a delivered call's transfer start to its sender's
  FileSent, the span of `goodputBps`: every resend and turnaround in it, not the connect or the
  close; Goodput, above, says where it starts), confirmed file bytes and `sent_rungs` (DATA
  key-downs per rung, e.g. `4=2 5=1`, blank if none or any rung is unknown).
  Then the receiver's climbs from its call trace (`climbsOf`, trace.hpp): `climbs`,
  `judged_climbs` (those with a next run; the call's last climb cannot be judged),
  `failed_climbs` (dropped from after serving fewer encoded body bytes per second than the rung it left),
  `repeated_climbs` (back to a rung where a climb failed), `drops`, `failed_climb_cost_bytes`
  (the encoded body bytes failed climbs fell short of the left rung's rate), `repeated_climb_cost_bytes`
  (the failed repeats' share) and `settled_rungs`, each rung's run of settled bursts in order
  (`4x3 5x2`).
  Next come `arm` and `policy`, followed by the cell's direction, B-to-A SNR,
  level scripts, geometry and level trace (Paths, below), then `picked_rung`
  and `first_sent_rung`. Both observations come from the file sender, whichever
  station called, even when the sweep writes no logs. For an automatic start
  (`first_rung` set to `kNoRung`), `picked_rung` is the effective rung the caller
  reports at Connected, including its fallback. A fixed start or an unheard
  answer leaves it blank. The first FrameSent with a nonzero DATA frame count
  gives `first_sent_rung` in either mode. A call can connect and time out
  before that report, leaving only the pick.
  After the handshake flags `short_done` and `fallback`, `stream_bytes` reports the
  complete stream selected at the caller's connection. It is zero when the caller
  never connected. The next columns describe the queued file even on a failed setup.
  Its `item_bytes` includes `header_bytes`, eight for raw or twelve for DEFLATE.
  A full Connect, including a fallback, uses that item alone. A short connection
  prepends the caller's 18-byte callsign item, and so does a call that opened with a first
  burst, by whichever exchange it connects or if it never does. Neither size saturates.
  Paired calls must agree on the file item and its header by seed. Each arm's stream
  must agree with its own setup. Reports pair only within one layout. Older tables
  give the file item as `stream_bytes` even on setup failure, or omit all lengths.

  The column `sent_path` records DATA reports in order. For example,
  `3x2 command 4x2 local 3x1` means two robust bursts, two OFDM bursts after
  a command, then a return to robust after two unheard answers. Each count
  describes one run of consecutive reports on a rung. No DATA leaves it blank.
  The trace must match the sender's FrameSent events in order, end sample,
  rung and frame count, even for a burst that ended after disconnect.
  A report describes the planned slots. The air audit separately checks
  which members fit before the cutoff.

  A change needs an accepted Recut on the previous turn and a subsequent
  DATA report in the same call at the resulting rung and epoch. An applied
  ACK naming that rung gives `command`, including a scripted request that
  took effect. A miss, an unusable reply or a command naming the sender's
  own rung is an unheard turn, and two in a row at the rung cause a `local` drop: the
  audit refuses one after a single turn. On probation this can undo the entire
  climb. A walk down crosses from any OFDM rung to 3 after two turns there, following another
  `local` step or as the last change the epoch bound allows (link.md, Timeouts and failure). A
  frame whose sends ran out at the rung also causes a `local` drop of
  one rung, after any answer: the Recut's cause says so. An ignored request or a final ACK with no following transmission
  adds no change. Receiver settlements remain in `settled_rungs`.

  The final column, `first_burst`, is 1 when DATA went out before the caller connected. That
  burst's rung is `first_sent_rung`, which then need not be the call's pick.

  The column `later_short_bursts` counts the file sender's DATA key-downs behind the
  short chirp after its first, from its call trace (`CallTrace::chirp`). The first burst's
  chirp comes from the handshake; each later one from the applied ACK before it (session.md).
  It is evidence that later Short key-downs happened, not a pass criterion for one call: a
  one-burst transfer reports zero, and so does a call whose ACKs all name Full because rate
  prices the short chirp above its saving at that reading and rung. A check that Short is used
  counts over a cell, at readings and rungs where rate names Short.

  The window and automatic-start readers match sender reports to DATA on
  the air timeline. Their two cards have zero clock offset. After the sender
  reports transfer failure while connected, one previously committed burst
  can still finish, even after disconnect. Its first DATA sample must be at
  or after connection and strictly before failure. The end and rung must
  still match the report. This gives no delivery credit.

  Both comparison tools
  require each call's arm and policy to match its own `summary.csv` row,
  including the full script for a scripted hold. Older tables missing either
  label cannot be paired. A delivery requires a connection time. When present
  it must lie between zero and elapsed time, inclusive. A table with `transfer_s` has it
  exactly on its delivered calls, above zero and at most the elapsed time; older tables
  have no column.
  Each file counts once on whole delivery. Count
  through both verdicts on the air clock or charge the timeout. The last
  callback can run past the air limit. Count a verdict only if the card
  reaches its stamp by the last air sample, inclusive (`airEdge`). Match
  each taken file to its receipt in queue order before dropping late copies.
  Keep key-down reports for the trace check even when they finish later.
  At a coincident edge both clocks report the same seconds. Preserve
  fractional card times at other edges. A handshake
  failure ends the call at the caller's failure. A peer that never accepted
  DATA can disconnect without a transfer verdict. Count that disconnect as
  the peer's end and still wait for the sender. The trace tests subtract
  the callsign and the actual file header and check disjoint encoded body intervals across
  retransmissions and re-cuts. A compressed interval has no direct original file offset.
* `summary.csv` gives the ceilings first. For bandwidth B equal to carrier
  count times bin spacing, the optimistic Shannon bound in bits/s is
  B log2(1 + PEP/noise × 3000/B), using the specified 3 kHz noise reference.
  Keep this wideband channel reference for every starting waveform.
  `raw_bps` bounds the initial rung alone. For OFDM it includes cyclic prefix time
  and counts every carrier on every symbol as data, even slots used for pilots,
  training or the descriptor. For robust DATA, divide the information block's
  bits by the modem's frame duration, including spread pilots or the DQPSK reference
  symbol and excluding burst overhead. After a rung change the audit uses the capacity of each
  complete member at its transmitted rung. The mean gives each call equal weight.
  The pooled rate divides all delivered bits by all elapsed seconds.
  Failures contribute zero bits and their full duration. `transfer_bps` divides
  the delivered calls' bits by their `transfer_s`, pooled: the file's own rate, blank
  without a delivery (failures are counted only in `failures` and `failed_s`). The first lowest
  pooled rate marks the worst cell in this run. Intervals are the central
  95% of 10,000 whole-seed bootstrap draws, using the same indices in each
  arm. A cell with identical outcomes has no observed spread. The settings
  columns record geometry, peak, dial offset, relative card clock error,
  radio keying and the timeout rounded to air samples, then the cell's
  direction, B-to-A SNR and level scripts. Different radio
  settings can give identical logs when a call ends before the handshake.

For the no-data fixture, run
`python tests/tools/check_call_pair.py HOLD_DIRECTORY COMMANDS_DIRECTORY`
on the two outputs. It verifies both sets of labels and requires all other call
fields to match. One logging mode covers every cell and seed in both arms.
With `logs=on` the checker compares all station records byte for byte and
requires matching air timelines for audited calls. A partial set fails at
the first missing or inconsistent file. The last ACK can carry different
commands even when both station logs and delivery times agree.
With `logs=off` the comparison covers only the tables. A copy stripped of
every log looks the same as a sweep that wrote only tables.

Credit either zero bytes or the whole file. A positive
count requires `file_sent` at the sender and `file_received` at its peer,
with no call or transfer failure. Both events can still earn zero bytes
because the logs omit the file comparison. Each card takes half the relative
clock error, A slow and B fast for a positive offset. Convert each verdict to the air clock
before taking the later of the two. Check unfinished calls against the
timeout, then the pooled rate and failed airtime against individual calls.

For a paired comparison run
`python tests/tools/paired_calls.py HOLD_DIRECTORY COMMANDS_DIRECTORY NEW_DIRECTORY`.
For every success and failure require `0 < elapsed_s <= timeout_samples / 48000`.
Read the limit as a positive decimal `SampleTime` without leading zeros.
Compare the recorded 17-digit seconds directly on the air clock, with no
extra clock correction or sample tolerance.

Check each call against its declared first rung, including timeouts. A nonempty
`sent_rungs` must include that rung exactly once with a positive count. The list
is sorted by rung, so it can disprove a declared start but cannot establish the
order of transmissions. An empty list gives no evidence either way.

Read the two start columns together. Older fixed-rung tables may omit both.
For `initial_rung=auto` both columns are required, with a pick exactly when
the caller connected. For a fixed start the pick must be blank. A first DATA
report must agree with the pick or fixed setting for that seed, even on a
failed transfer. A nonempty histogram or a delivery requires a first report.
When both arms received a pick for the same cell and seed, those picks must
agree unless one used a short connection and one a fallback, each verified against
its stream size. The fallback reads a different chirp and prices a shorter stream.
An unheard reply still counts as a failed call in the comparison.
With station logs, the identical-call check verifies `connect_s` against the
caller's first `connected` event on the air clock, even before any DATA.
The answerer can connect while its reply goes unheard. The caller's log
establishes receipt and its time, but omits the rung at connection. The
first `data_sent` in that log independently checks `first_sent_rung`.

Both this report and the identical-call check read the audit even if the sweep's
exit was ignored. Each audited cell must cover all seeds, pass each hard check
and account for the whole duration. Count the samples whose start time is
strictly before each call's end, then sum. Check the last candidate in seconds.
For example, a 17 ms cutoff includes exactly 816 samples even though multiplying
its stored seconds by 48000 can give slightly more than 816.
An interrupted transfer still contributes its full time.
Two historical inputs without audit fields can be compared as `preview`.
They cannot be mixed with an audited arm. The paired tables mark verified
summaries `clean` and reject a failed or incomplete audit before writing files.

Match each cell (SNR, direction, B-to-A SNR, level scripts) and seed once,
regardless of row order. For slow fades, require identical finite knots
from second zero through the deadline for each pair. `pairs.csv` and `summary.csv` end with the cell's columns.
Each call must record the geometry in its cell's summary. Both arms must use
the same geometry, radio, channel, file size, initial rung, deadline and seed block. Event
times can diverge. `pairs.csv` gives commands minus hold in delivered
bits per elapsed second and in elapsed seconds for every seed. A failure
contributes zero rate and its full duration. A faster failure can reduce
elapsed time, so read both measures together with the per-arm failures.
`summary.csv` keeps both policy labels and gives the two means and their
central 95% intervals. Resample the paired differences in seed order with
the same SplitMix64 draws and ranks as the individual arms. Comparing
the two separate intervals would discard the pairing.

#### The air audit

Every whole call runs the audit. The sweep prints a verdict per seed and
includes pooled audit totals in `summary.csv`. With `--timeline 1` it writes
`timeline-CELL-SEED.csv` alongside the station event log. The default writes
only `summary.csv` and `calls.csv`. An audit failure takes precedence over a
missed delivery target. The first failing cell and seed in plan order set
the exit code, independent of worker count.

The timeline uses half-open intervals on the simulator's air clock. Split at every
change of either radio's keyed, on-air, clipped or deaf state (sim.md, The air's
record) and at the supplied frame and turn boundaries. Stop at the scored elapsed
time, even when a key continues. A silent radio can still be keyed. A reply during
the peer's recovery can reach a deaf receiver even though only one station keys.

Check the actual rows in order from zero to elapsed. A gap and an overlap of the
same size cancel in a sum. Each row must have positive length and start at the
end of the previous row. One sample with both stations keyed is already a fault.
Read each reported key's delay on its own station clock before conversion to air
time. Subtract the scheduled frame start from the actual one, including for a
closed empty span. Exactly the wire's maximum answer lateness is allowed. A key
still open at cutoff has no report from which to measure a delay.

Require each DATA key that starts before and ends by the cutoff to have its
matching burst report immediately after the span, followed by exactly the
declared members in slot order. This includes keys that finish after a logical
disconnect. Missing or stray records stop the audit. A turn cancelled by the
sender can still carry members the receiver accepted. The cancellation itself
grants no delivery credit.

Use each transmitted rung's member positions relative to `chirp_at`. For OFDM
include the descriptor when reported. Only `TraceAnchor::Omitted` puts its first
sample at `chirp_at` and requires a descriptor. A late or below-floor burst
still starts there with its chirp. Robust members start after the wide
chirp, with a single peak-control tail after the final member. The chirp's length (an OFDM
anchor's, a robust head's) is the record's `CallTrace::chirp`, never inferred from where the
audio ended: a Full burst cut short looks like a whole Short one. A crossing can
change both frame lengths and capacity. Count capacity for complete frames
through the actual end and the call cutoff, and for a frame stopped once as many coded
bits went out as it holds information bits, so it can decode: its data cells' bits, none of its
training or pilots, the symbol or spread slot it stopped in counted whole.
 Each contributes its rung's stream
capacity, repeats included. Reproduce each sender's deterministic `link::encodeFile`
offline, even after a lost handshake. Select the stream by the caller's final
Connected and match the answerer's setup by sequence. A short file identifies
the caller inside DATA. A public caller Ident during the transfer fails the audit.
The closing Ident remains separate. The member timeline keeps stream offsets and
marks the half-open `callsign=begin..end` intersection on every copy carrying one.
By the delivery verdict the sender's Acknowledged ranges and receiver's Covered
ranges must each span that complete stream. Its size, including headers, must fit
the capacity sum. Its bits divided by the original elapsed seconds must fit the
seed's Shannon ceiling after drawing its channel. A failed transfer earns zero bits. Application
goodput measures the original bytes delivered after expansion.
At a burst's start a member is a duplicate only if the sender already has every
stream byte acknowledged. A slot repeated within this burst cannot establish that.

Check every ACK as sent, including replies the sender missed. At its frame start
take the union of earlier Accepted ranges on the receiver clock. It includes
out-of-order pieces and all headers. On a short file, even an empty Ack requires the
entire callsign item accepted and the callee's PeerIdentified for this caller and
sequence strictly before the Ack starts. Covered can lag across a hole. A staged
frame counts at adoption. Unwrap the ACK's group against the planned sequence
numbers of its epoch. A stopped burst reserves its whole window. An ACK can
claim a member cut short on air if the receiver accepted all its bytes. A slot
that never started must first be transmitted in a repeat. Check the cumulative
prefix and each mask bit against the accepted union. A re-cut abandons earlier
holes without claiming them. When the sender uses a word,
require exactly one matching transmission between that turn's DATA end and the
verdict, comparing both clocks on the air. Each newly acknowledged interval must
belong to that word's claim.

Pair a receiver's settled burst to a unique transmitted start (chirp or first
descriptor sample) within the reply guard on the air clock. Advance it by the radio
filter delay from the simulator's first ray. Remove both card buffers from that
offset since the trace timestamps already account for them. Keep the original
transmit times for airtime. The two burst counters advance independently.

Match slots only when the rung used to read the members agrees with the
transmitted rung. A missing descriptor still allows this match. When a unique
start matches but the receiver used a different rung, count the burst once in
`audit_wrong_rung_bursts` and leave its reads unpaired. An unknown read rung
also leaves the reads unpaired without counting a mismatch. On a decode, check
the epoch and the wire sequence number.
Keep unpaired reads and acceptances visible. The first decoded copy matching an
acceptance earns the credit, even when a later burst adopts it. Match the call,
epoch, wire sequence and stream range. Never use an acceptance beyond cutoff.

For each member, duplicate takes precedence, then useful (newly accepted),
redundant (decoded without a new acceptance), then refused. Count every wire
refusal for investigation. Only the remaining loss splits at the other radio's
deaf edges. A frame decoded through partial deafness keeps its whole category.
Each frame edge starts at the first air sample whose card position reaches it.

Charge each slice once. Both keyed wins first. A single keyed radio pays for
the reported audio that reached the air, including DATA framing outside the
complete members, and for keying overhead during lead, attack, release and
hang. An unreported key still active at cutoff stays open, with no inferred
members. Count clipped samples separately inside reported audio only. A useful
member that survived several deaf intervals still counts as one survivor.

On idle air charge recovery first, then any uncovered part of a late key's
delay. Test the whole delay against the wire limit even when a peer used some
of that time. Listen until the first key. Between keys count turnaround up to
the previous transmission's latest reply start, then dead air. Compute that
edge with link's reply window on the transmitting card, using its announced
deaf-after, before moving to air time. Count final silence as close. Sum the
same half-open rows that are checked and available to the timeline writer.

An audit pass says the accounting held. A timed-out transfer can pass this
check and earn zero bytes. The verdict names the cell row, seed and one-based
call within that row. Report every failing check at its first time in seconds
from the call command. Capacity and Shannon apply at the scored end. The first
failure in air time decides the exit for a call. Ties use this order.

| Check | Exit |
| --- | --- |
| False ACK or no unique origin | 5 |
| Delivered stream bytes exceed sent capacity | 6 |
| Delivered stream bits per elapsed second exceed this seed's Shannon ceiling | 7 |
| Both stations keyed | 8 |
| Key later than the answer envelope | 9 |
| Gap or overlap in the timeline | 10 |

Pool the integer category samples over calls. The audit columns also count
invalid calls and calls failing each check. One call can fail several checks.
Report exposure to a deaf peer separately for DATA, ACK and control, and
clipping inside reported frames, in seconds. These durations overlap the
categories. Never add them to elapsed time.

The optional timeline has one CSV row per charged slice, in air sample order.
`start,end` are half-open. `station` names the physical A or B, AB for both,
or is blank during silence. `category` matches the corresponding sample total.
`kind,rung` identify the reported key and actual DATA rung where known.
`detail` names a DATA key-down's turn, epoch and chirp (`chirp=short|full`, as keyed), and a
member's slot, unwrapped sequence, half-open stream
byte range including the header, and acceptance. ACKs carry the group, mask,
commanded rung and claim validity. A Close or an unverified reply has no implied
byte claim. The deaf and clipped flags identify the affected radios even outside
a reported frame.

#### Reading a call

From the repository root, draw either direction of one saved call with

```
python -I -B tests/tools/air_picture.py DIR/timeline-CELL-SEED.csv call.svg
```

The output is a self-contained SVG. Choose a fresh filename. Both lanes use the
same 48 kHz air clock, including when the cards drift. A and B stay in place when
the file direction changes. Shared silence and AB charges span both lanes and
count once in the totals. A dark stripe marks receiver deafness and a red stripe
marks clipping, on the affected radio. Zoom in and hover over an interval for
its exact sample range and the writer's frame detail. A split across two rows
can be one member. Thin intervals may be smaller than a pixel.

The picture reads the timeline through `air_rows.py`, which checks the observed
partition from zero, the station, category, key kind and reported rung.
A picture can also show a failed call or an unfinished key. Only the sweep
audit and its companion logs can establish the cutoff, ACK validity and delivery.

#### Paths

A whole call's two directions are set apart, for A/Bs whose effect depends on which way a frame
goes (an ACK that follows the burst's rung) or on a channel that moves during the call:

```
transfer_sweep --arm hold --rung 4|auto --out DIR --snr-db 10 [--snr-ba-db 4[,...]]
               [--direction ab[,ba]] [--level 0:0,60:0,120:-15] [--level-ba T:DB[,...]]
```

- **Per-direction SNR.** `--snr-db` is the A-to-B SNR (each sender's PEP over the other's noise
  in 3 kHz), `--snr-ba-db` the B-to-A one; without it each cell runs its `--snr-db` both ways.
- **Role swap.** `--direction ab` (the default) has A call and send the file to B, `ba` has B
  call and send it to A: the engine's caller is its file's sender. The stations keep their
  identities (A is station 0, its dial and card half the offsets below B's; the records' letters
  are the stations', not the roles), so `ba` carries the file over the B-to-A path. The sender's
  verdict reads on its own card's clock. A run's result names its two ends by role (`sender_`,
  `receiver_`), never by letter; the M3 table's A and B are stations, its calls A to B.
- **Level scripts.** `--level T:DB,...` adds DB dB at T seconds of air time to both directions,
  linear between points and held past its ends (`sim::LevelProfile`); `--level-ba` gives B to A
  its own. A falling channel is its points (`0:0,60:-20`). The clock is the air's: t = 0 at the
  air's first sample, before which the tool places the call (sim's Slow level changes); the
  caller's first transmitted sample follows by its engine's and radio's latency. The script is
  keyed to neither that key-down, which an arm could move, nor a call phase or wall time, so two
  arms on one seed and script meet the same fade at the same air time whatever either sends.
- **Slow fading.** In place of both level scripts, `--slow-fade SIGMA_DB:TAU_S`
  draws the Gauss–Markov level in sim with positive standard deviation in dB
  and correlation time in seconds. Use `--slow-fade 3:60` for rate.md's
  primary comparison. The air clock starts at zero and continues through
  silence. One-second knots cover the timeout rounded to air samples, up
  to and including the next whole second for a fractional deadline.
  Both directions share the slow mean. Fast fading and noise retain their
  original streams. The slow level uses a named child of the call seed
  keyed by the file direction, both SNRs and the fading channel. Changing
  the order of the grid, worker count, arm or wish list preserves the draw.
  Only the simulated path and offline scorer receive the levels.
  Both CSV tables identify the profile in `level_ab` and `level_ba` as
  `slow-fade 3:60` for the primary comparison. The `level_trace` column of
  `calls.csv` records the actual `T:DB` points separated by spaces.
  The cell's Shannon ceiling uses the highest scheduled data-path SNR
  across all knots and seeds, including unsuccessful calls.
- **The grid.** Every `--snr-db` with every `--snr-ba-db` and every `--direction`, in that order
  of nesting; with none of the new options, cell i is the i-th SNR as before. Two cells alike, or
  an SNR either way outside SPEC's -12 to 25 dB, are refused. A cell's ceilings are at the
  highest SNR its data direction reaches (its script's highest point).
- **Geometry.** Wideband only: the engine runs no 500 Hz call yet (`StationSettings::band`
  accepts `Band::Wide` alone until one is built, engine.md, The 500 Hz call), so `--geometry`
  takes `wide` alone and every record says so.
- **Records.** Every `calls.csv` includes
  `direction,snr_ba_db,level_ab,level_ba,geometry,level_trace`.
  In `summary.csv` the first four of these fields precede the audit totals.
  A level script's id is its points joined by spaces, or `none` for a
  constant level. Both scripts and constant levels use `none` in
  `level_trace`. Both comparison tools require the column and share the
  CSV reader so that even a long fade fits. `check_call_pair.py` reads
  the sender from the direction and matches each call's cell to its row.
- **Tests.** `test_transfer_sweep` builds each cell's air as the tool does (`airOf`): both
  scripts at their air times on both paths, in the level and in the gain; each direction's SNR
  in its truth and in the gains' ratio; two arms on one seed and script, one quiet and one keying
  tones at other times, meeting the same response on both paths at every quarter second (a
  third seed differs); B's dial change (`Radios::dial_change`) on both paths, A hearing B move up
  and B hearing A move down; and, isolated, a whole call with `ba` at 15 dB, 100 ppm, delivered B
  to A with B's verdict on B's clock and B's key-downs and ACK windows as the result's sender's.
  `test_dial_swing` (its own isolated job, `transfer_sweep_dial_swing`) runs whole calls through
  B's dial moving mid-call (sim.md, Dial changes): a 4 Hz step during the data on wideband QPSK
  R1/2 at 20 dB (4 KiB) and on the spread rung at 0 dB (300 bytes), and a 0.05 Hz/s drift over a
  wideband call; each delivers, the dial having moved between Connected and FileSent.
  An isolated short call sends four hourly weather observations and a second call sends
  256 seeded random bytes under the same settings. The bulletin compresses and the random
  file stays raw. Both require exact delivery once, full stream coverage and a clean air
  audit. Every command-line sweep keeps the seeded random file source.
  Each new option's malformed value, and each
  without `--arm`, exits 2 naming it (`transfer_sweep_refuses_*`).

## robust_fer

### Short chirps

`robust_fer --chirp short` sends each DATA frame behind the band's short chirp (sync.md, Short
chirps). The receiver is the station's, holding both chirp lengths, and its expectation names
the short chirp at the prior an engine supplies: centred on the offset the receiver hears, within
the span of a frame read at its own full chirp (`phantomBoundHz`) grown by the dial's drift over
10 s (`kShortPriorAgeS`): 5.3 Hz, 1.0 Hz at 500 Hz (`shortPriorBoundHz`). Its outcomes are tx `station.short` by default, and
`--chirp full` (the default) on the same seeds pairs with them frame by frame
(`paired_outcomes.py --by tx`): the difference is every frame the short chirp loses, to
detection, lock or CFO, the input of rate's loss tables.

`--prior-error-hz E` centres that prior E Hz above the offset heard, |E| up to the bound: a
station's prior may stand anywhere there. rx reads the short chirp at the prior only after its
detector reported it, so the detector's reports are the same in every arm; the frame's read is
not (the spread search's grid and DQPSK's residual are centred on the prior). A nonzero E is the
arm `station.short.priorpE` (or `.priormE`) on the same seeds, so each pairs with the full and
the centred arms: the table holds for any prior in its bound when its edges (E = -5.3, +5.3) and
half a spread grid step (about 0.9 Hz) lose no more than the centred arm.

`--prior-bound-hz B` widens (or narrows) that prior's bound, 0 < B below the short chirp's own
phantom bound (19.2 Hz): from that bound rx reads the frame at the chirp's own estimate instead
(`readShortAt`). A station's prior grows past 5.3 Hz on every named frame (`namedChirpPrior` adds
the dial's drift over each turn), and spread searches its CFO across the whole bound, so its table
is measured at the widest bound rx reads at too (rate.md, Short chirps). A given B is the arm
`station.short.boundB` on the same seeds (after the prior's error, `station.short.priorpE.boundB`),
paired with the full and centred arms.

`--prior previous` gives the prior a station actually holds, for a shape whose read leans on the
prior's centre (DQPSK; rate.md, Short chirps). Before each frame the receiver hears the sender's
frame before it: the same rung behind the full chirp, on its own draw (the seed with its top bit
set). A station names the short chirp only after a frame it decoded, at the prior it keeps from
that frame (`engine::namedChirpPrior`: its CFO reading, its span grown by the dial's drift to the
latest the named frame may start, 10 s after its chirp). So the short frame is read at that
prior, and it goes Full when the frame before failed. Both arms hear the frame before, `--chirp
full --prior previous` (tx `station`) and `--chirp short --prior previous` (tx
`station.short.previous`), so each frame's prior column, "previous" or "unheard", is the same in
both, and the pairs on "previous" are the frames a station would name Short. The prior's error is
the CFO reading's own on that channel and SNR, and on fading the frame before's fade is not the
frame's, as in a call.

### Short-call paired trials

For each point the command takes one SNR and one range of seeds.

```
robust_fer --control short3|call-signature|answer-signature --code 336
           --fading awgn|good|moderate|poor --snr-db S --cell NAME
           --seed FIRST --frames COUNT [--jobs N] --outcomes FILE
```

Only the self-test exercises 224. In channel order AWGN, Good, Moderate, Poor, the pilot
(`short3`) allocates 200 seeds per point from 1,061,000 in increasing 2 dB steps.
AWGN runs from -14 through 0 dB, the others from -10 through +10. The last 800 fit
seeds stay unused. In the same channel order allocate 1,000 validation seeds to the
call then 1,000 to the answer, starting at 1,070,000. A job may take part of one
point. Its seeds must stay within that block. The validation SNR must be on the
half-dB grid. Keep the clocks and dials aligned.

The tool appends the question 2 header and rows defined in the study protocol.
Use letters, digits, underscores and hyphens in the cell name. Workers write rows
in seed order through one writer. A header mismatch exits 4. A missing pilot
signature field stays blank and a signature failure is 0.

Run `python3 -I -B tools/sweep_common/short_pair.py --pilot FIT...` to select
the points and list both starting seeds per channel. The pilot crossing must
hold at every higher grid point. A wholly passing grid gives an upper bound at
its lowest point. A failed top point makes the pilot inconclusive. Add `--paired VALIDATION...`
to score the eight comparisons against those same points. The reader requires
each planned seed exactly once at its assigned role, channel, SNR and code.
A valid report exits 0 even if a comparison fails. The verdict compares the
unrounded one-sided Tango upper limit for frame 3 minus signature to 0.02.

The pilot reads frame 3 alone. A comparison reads it and a call or answer signature
on separate copies of the same channel draw. Each copy starts both cards, the path and
the noise at the same sample and seed. The signature class and ShortConnect fields use
independent streams. The trial draws one fresh caller and callee for both frames.
Both receivers use the station's bounded detector and read budget.
Only the awaited signature's hash is pinned. The callee knows the frame 3 code it named
and verifies the frame under its own callsign key.

The first accepted frame must match the sent modulation, code and information at its
own chirp. Its live input count must be at most the true frame end plus one receiver
step, the analytic allowance and one card period. This measures the receive side before
the separate CPU hold and transmitter turn. A decision at recording end earns no credit.
`robust_fer --control self-test` checks the two roles at each code and the deadline.

`robust_fer --control short-chirp --code 224|336 --fading CHANNEL --snr-db S[,S...] --seed N
--frames N [--jobs N] [--dial-hz D] [--clock-ppm P] [--band wide|narrow] [--if-filter LOW,HIGH]`
measures what the short chirp costs the short
call's frames 3 and 4, whose shapes their codes give. Each seed's receiver hears the call signature
on a draw of its own, then frame 3 behind each chirp on one draw, the short one at the prior the
station keeps from that signature. A row: `channel,snr_db,code,seed,named,reading_db,full,short`;
`named` 0 when the signature failed or its prior is too wide to read at, where a station names the
full chirp and the short arm does not run. A frame counts by the time a station has read it: its end, its
reader's tail (longer at 500 Hz, whose chips are), the receiver's step and filter delay and one card
period (`shortFrameDue`).

### Foreign traffic listener

```text
robust_fer --foreign KIND --seed N --frames N --cell NAME --outcomes FILE
           [--jobs N] [--margins FILE]
```

Choose `mixture`, `opposite`, `one_bit`, `classes`, `near_far`, `two_callers`,
`legacy` or `noise`. Use an explicit slice of that case's range in the short-call
study. Each frame is a trial, one simultaneous pair for `two_callers` and one
simulated hour for `noise`. Supply a separate `--margins` file for noise only.
Keep each output file to one writer at a time. Workers return observations
in seed order. An invalid plan returns 2 and a refused output header returns 4.

`robust_fer --foreign self-test` drives a short-call station over the simulated air, at
10 dB. The idle station listens for a call. In the timed case it first keys a call signature
to a silent peer. The test places the incoming chirp halfway through that peer's answer
window using the actual outgoing frame end, the announced deaf-after class, the full
reply window including round-trip propagation, and the simulator's path delay.
Count each `FrameSent` after the listener's own
call once, including key-downs without an associated control or decode.
The listener sees only the received audio.

Observe one maximum burst from signal onset. If an idle station sends an answer
signature, the test supplies no third frame. Keep listening through the separate
closing Ident it owes on timeout. Bound this wait by the latest third frame and
the latest Ident, using the longest control and maximum deaf time for both. A
missing closing report invalidates the trial. Count the Ident even after a wanted
signature. Only its answer is invited. A timed caller's
trial ends sooner if its own full redial does: it is deaf from that key-down's start, and
the redial answers no signal, so it is not counted.

A valid signature and an unrelated station with the same hash must each provoke a reply.
An unrelated hash and the opposite role at the expected hash must each reach the receiver
without provoking one. These controls exercise the counter separately from registered trials.
A final FrameHeard event alone does not measure the decoder's work.

The mixture draws the transmission before the listener runs. Of 60 equally likely
tickets, 14 go to each DATA rung from 1 to 3, and three each to Connect, ConnectAck,
Disconnect, Ident and each signature role. The caller and callee use fresh synthetic
callsigns. Their hashes differ from one another and from both the listener and its
silent peer. The DATA member and full controls use that call's callee-bound keys.
Independent draws choose the listening mode, channel, SNR, signature class and answer
code. The test checks repeatable audio for all nine kinds without scoring any trials.

The six harder cases stay separate from the mixture. For the opposite role the
synthetic callsign `K0GTVDU` hashes to wire's `0xABCDEF`. Use it as the idle station
or as the peer expected by a caller. Test each bit of the awaited hash separately,
and both answer codes across all sixteen classes. The near and far trial adds a
wanted signature to one +20 dB transmission. Two simultaneous callers send to the
same foreign station with independently drawn classes. A legacy caller sends a
full Connect.

A noise trial drives one idle station with no path to another transmitter.
The tool waits out the input prefill and runs every virtual card period. It
drains the station's decode hold and counts reports from exactly the requested
sample interval. The self-test uses three simulated seconds.

The trial table separates actual key-downs from unintended accepts. In near and
far, credit only a first, timely signature matching the wanted role, address,
class and code at its own chirp. A later acceptance cannot repair the first one.
Exclude only the actual reply to that wanted hit from `keyed`. Near and far
also report `raw_keyed` including the invited reply, without scoring it. The station
self-test checks both listening hashes against the Python reader.
The noise table uses a zero-based reading index within each trial. Keep a row
even for an unscored search, with an empty margin. The summary gives the minimum
signed margin among scored searches or an empty field when none had a score.

Run `python -I -B tools/sweep_common/short_foreign.py --outcomes FILE ... --margins FILE ...`
on the complete set of question 1 tables. The reader rejects missing, duplicated,
misassigned or unused streams and checks each noise minimum against the reading
table. The count includes unscored readings. Even a missing last row that leaves
the minimum unchanged invalidates that hour. Keep the reading file even when
it contains only the header. The six hard cases stay separate. Count each
simultaneous pair as two transmissions and one independent opportunity.

With zero events, report the study's one-sided 95 % approximation of three
divided by the number of trials. The mixture and five hard cases count
uninvited key-downs. The near and far case and the noise hours count unintended
acceptances. A wrong acceptance there removes the bound even if the station
stays silent. A wanted signature in near and far can legitimately elicit a reply.

The mixture and noise decide the primary pass. Investigate any uninvited
acceptance in a hard case before the next question. Report its seed and the
trial's minimum margin to locate the original data. The minimum need not
belong to that acceptance.

### DATA and control sweeps

The robust DATA frame's frame error rate against the channel SNR through a station's own path
(`tools/robust_fer`): a full DATA frame of random payload at a random seq, stream offset, epoch and
rebase flag, packed and sealed as engine's DataSender does (`wire::packData`, then
`wire::sealInfoBlock` under the call's data key), fec's encode, tx's burst (`tx::renderJob`: a
`RobustBurst` of the one frame, its dual chirp UpDown, at the stations' peak), the sweeps' two
radios on `sim::Air`, and `rx::RobustReceiver` as a station builds it (`engine::stationShapes`:
every control and data shape, tried shortest first). The sweep names a one-member burst at the
requested rung and installs the answerer's `engine::DataReceiver::expectation().accepts`.
Each candidate's own code selects the check. DATA uses the call's data key. The station's
`session::ControlCheck` checks a peer's control frame, including the code for its kind. Both
keys bind the callee's callsign through `wire::callPairKey`. Frame f of a point runs on seed + f
(its content, the noise and the fading), whatever `--jobs` (threads).

```
robust_fer --rung 1[,2,3] --snr-db S[,S...] [--fading awgn|good|moderate|poor] [--dial-hz 7.3]
           [--clock-ppm 0] [--frames 200] [--seed 1] [--jobs 1] [--require-fer F] [--outcomes FILE [--tx-label NAME]]
           [--read-budget BOUND:READ:PASS] [--if-filter LOW,HIGH[,SKIRT[,TILT]]] [--band wide|narrow]
robust_fer --self-test
robust_fer --control connect|answer|disconnect --modem spread --seed N --frames N --snr-db S[,S...]
           [--jobs N] [--fading awgn|good|moderate|poor] [--dial-hz HZ] [--clock-ppm PPM]
           [--if-filter LOW,HIGH[,SKIRT[,TILT]]] [--outcomes FILE]
robust_fer --control listen|peer --modem spread --seed N --frames N [--jobs N]
robust_fer --control self-test
```

The control sweep uses the station's shapes, wire acceptance and slowest-station
read budget. Signal frames use seeds 72001 through 72500. Each listening trial
covers one minute of noise, with first-contact acceptance for `listen` and the
peer's key for `peer`. These trials use seeds 72501 through 74000. A run must
fit within its seed range. The CSV records the live decision separately from
work done on end of input. A wrong acceptance, including the right bytes on the
wrong modem, or a first exact acceptance only at end of input gives exit 3.
A missed frame alone is a measurement. For the original paired study and its two
modems, use `67f2b434` and the protocol at `3fb0cbbc`.

- **Rungs**: 1 spread R3/14, 2 spread R3/7, 3 DQPSK R1/4: a 480-bit block each, 10.24, 5.12 and
  2.58 s a frame after its 1.2 s chirp (rx.md, Data shapes), each the station's own DATA frame to
  a receiver holding the station's shapes. The row names the frame: its rung, its modem and its
  code rate (`1 spread R3/14`).
- **The SNR is connect_sweep's and transfer_sweep's `--snr-db`.** The radios are theirs
  (`sweep::stationConfig`: each radio's PEP 0.5 through its ALC and PA, the modem's peak 0.5,
  each receiver's noise floor, PTT by CAT, the dials and the cards each off by half of `--dial-hz`
  and `--clock-ppm` in opposite directions), and the pair's SNR is the channel SNR: the sending
  radio's output PEP over the receiving radio's noise in 3 kHz (sim.md, The SNR scale). A row at
  -12 dB AWGN is the M2 gate's -12 dB, one at -10 dB the M3 gate's. The spread modem has constant envelope.
  DQPSK's eight carriers ride under their peak. Every row checks the scale: its last columns are the
  receiver's own reading of each chirp (rx.md, Measure).
- **The judge reads rx's events in order.** Each FrameDecoded must pass that same call check at
  its own code and have the matching modulation. A DATA frame must also parse (`wire::parseData`
  checks reserved bits and partial-frame padding). Only a first acceptance at the sent shape with
  the sent bytes scores a decode. Every other accepted shape or block counts as a wrong acceptance.
  A later exact copy adds no error and cannot undo an earlier one. The self-test presents DATA
  and Disconnect in both orders, checks the wrong code and callee, and sends identical bytes
  through the judge at another DATA rung.
- **Paired arms (`--outcomes`).** Every frame's outcome is appended to FILE in the tools' one
  outcome format (`sweep_common/outcomes.hpp`, ofdm_fer's too). Binding the callee changes the
  transmitted bits at a given seed. The geometry setting `robust/callee` (`robust/callee/ppmP`
  at `--clock-ppm P`) keeps these rows separate from `robust` and `robust/ppmP` in both
  `paired_outcomes.py` and `rate_curves.py`. Run both arms at one commit and record the CSV
  run IDs with that commit. The rows also name the IF filter (`none`
  without one, so arms behind two filters never pair), no pilots, advance, lock error or prior,
  noise `sim`, tx NAME (default `station`). The lines are
  the frames the rows count, frame f at seed + f. Two arms built from two TX variants and run on
  the same seeds pair frame by frame in `ofdm_fer/paired_outcomes.py --by tx` (its whole-seed
  bootstrap and its one-sided bound on the 50 % point's shift); `robust_fer_writes_its_outcomes`
  checks the lines against the rows. The last three columns are the frame's reading as rx reports
  it (`rx::FrameEvidence`): the reported read's soft-bit information per coded bit before decoding
  (`bit_information`; a DPSK frame its other CFO reading decoded reports that reading's), its
  carrier SNR (`carrier_snr_db`) and its chirp's channel SNR (`chirp_snr_db`: the chirp's power
  over the floor measured before it, `sync::chirpChannelSnrDb`, what a Connect is picked on), from
  the frame's event when that event is at the frame's own shape (`rate::readingOf` takes no other
  either); all empty for a frame with no such event, the carrier SNR empty when rx heard no
  payload symbol; robust_fer_writes_its_outcomes checks the carrier SNR and the chirp's 7 dB apart
  between -4 and 3 dB and the chirp's within 1 dB of the channel's. The readings follow the outcome
  in the order they were added, and `paired_outcomes.py` and `rate_curves.py` read a file of an
  earlier header (without them, or without the chirp's) alike, the missing ones as none.
- **Rate's decode curves (`robust_fer/rate_curves.py`, python3 -I, stdlib).** `fit FILE...` fits
  each curve of the files (one rung and `--tx-label` arm, one setting) as rate.md's The curves
  describe: the logistic P = 1 / (1 + e^(-(x - x50) / width)) by maximum likelihood on every frame
  with a reading, in bit information and in carrier SNR, the channels pooled under a uniform prior
  (each channel's frames weighted to one total) with each channel's own x50 and width beside
("separable" where a channel's decodes split cleanly at one reading, a waterfall steeper than the
SNR grid, as AWGN's on OFDM: shown, never used, so it refuses nothing), and
  the AWGN frames' carrier SNR, and their chirp's channel SNR, over their channel SNR, with each
  mean per SNR so a reading that leaves the line shows. Intervals are whole-seed bootstraps: the first 1000 draws of the pinned
  resampler (`sweep_statistics.py`), a draw whose decodes are separable counted and left out.
  `shift FILE...` gives every ordered pair of modems of one arm its carrier shift (rate's
  `kCarrierShiftDb`, rate.md, Carrying a reading over), keyed as rate keys it: every curve of a
  modem pooled (`MODEMS`: the robust rungs' modems, `ROBUST_MODEMS`, and every OFDM rung its own,
  its held clip and limit setting its LTS reading; OFDM-to-OFDM pairs are not printed), and every
  robust modem's chirp onto every modem's carrier scale, its own's too (the connect pick's); per
  fading
  channel on frames paired at one channel, SNR, seed and dial, on AWGN through the offsets, and
  their mean only when all four channels gave one (a channel where the target never decides has
  no weight: it is printed `incomplete, missing ...`, and `predict --by carrier` refuses it). A
  curve has one setting across its fit and held-out rows, including geometry, filter, dial,
  pilots, advance, lock error, prior and noise. `curve_inputs.py` compares each selected curve
  with its own fit. The two curves may use different waveforms or clocks.
  `predict --by information|carrier|chirp --from RUNG/ARM --to RUNG/ARM --fit
  FILES FILE...` reads every frame of one curve at another through the curves and shift fitted on
  `--fit` (rate's `decodeOdds`: its bit information on the target's information curve, or its
  carrier SNR plus the modems' shift on the target's carrier curve; without a carrier SNR, odds 0
  from a robust frame and no vote from an OFDM member, whose LTS the meter reads none below its
  resolution, as rate's OFDM controller counts it;
  by chirp, its chirp's channel SNR plus the chirp's shift on the target's carrier curve, a frame
  without one left out, as the connect pick then keeps the configured rung; a frame with no
  reading is one rate never sees; only the target's pooled curve on that axis is
  fitted, so a separable curve on the other axis or of the source refuses nothing) and sets the mean against the target's frames
  on the same seeds, per channel and SNR, marking a prediction outside the decoded share's 95 %
  Wilson interval `over` or `under`, then per channel the error's range and the points marked.
  The command refuses a missing held-out curve or a comparison with no usable predictions.
  For each channel it reports how many SNR points common to both fit grids have a prediction
  and lists the missing SNRs. The shorter DQPSK sweep therefore limits the expected range.
  This check assumes the fit files cover the registered grids. It cannot detect a point
  already absent from the fit or replace the study's check of the seed lists.
  `rate_curves_self_test` (`test_rate_curves.py`) fits a curve and an offset of known truth back
  inside their intervals, checks that a channel's frame count does not move a pooled curve and
  that a pair's shift is its channels' mean, predicts one curve from another through an exact
  shift, counts a frame without a carrier SNR at odds 0 and an OFDM member without one as no vote,
  pools two curves of one modem into one
  shift, checks `ROBUST_MODEMS` against the modem robust_fer's rows name for each rung and every
  OFDM rung its own, refuses a mean with a channel missing, pairs frames only at one dial, carries
  a chirp's reading onto a carrier scale through its own shift and predicts there, reads a file of
  the header before the chirp as none and refuses readings out of order. It also checks a change
  of seal or clock in one curve, empty comparisons and a missing held-out channel.
- **Read budget (`--read-budget BOUND:READ:PASS`).** Unbudgeted by default: the receiver's
  expectation carries no `rx::ReadBudget`, and every read and pass runs. With the option it carries
  one, decode_bound BOUND and every robust modem's row at READ and PASS (whole samples at 48 kHz),
  on every shape rx tries on the frame's chirp (a station's rows differ by modem, rx.md, Decode
  costs per modem; the option prices them alike, so one run checks one modem's row). A frame
  is its burst's last, so its budget is BOUND: its first read is charged and always runs, the other
  reading and each later pass run while what was spent and their cost fit (at 13838:785 the
  spread modem can afford five later passes under 18144). Every
  row (its last column) and every crossing line names the budget, or "no budget". A capped run
  and an uncapped one on the same seeds and SNR pair frame by frame through `--outcomes` under two
  `--tx-label` names (`paired_outcomes.py --by tx`); the budget is not in the outcomes' key, so the
  two arms are one setting. The self-test runs a rung-2 (spread R3/7) frame refused at -15 dB
  under the spread modem's row: its read alone runs no later pass, R + 7 P runs all seven (the
  unbudgeted frame exactly), R + 7 P - 1 six.
- **Band (`--band narrow`).** The 500 Hz call's frame: that band's chirp and spread modem, the
  shapes its station listens for. A rung the band lacks (3) and a short chirp are refused. Its
  outcomes name the geometry `robust500/callee`, so they never pool with the wideband's.
- **IF filter (`--if-filter LOW,HIGH[,SKIRT[,TILT]]`).** ofdm_fer's option and parser
  (`sweep::parseIfFilter`): the receiving radio's IF filter (`sim::ReceiverConfig::if_filter` of
  station B, `stationConfigs`), the sender's radio unfiltered, the same filter whichever rung the
  frame rides. None when absent: the audio passes as
  it arrives. #248's 2.4 kHz filter is `300,2700,150`, tilted `300,2700,150,-6` or `...,6`. The
  filter shapes the noise with the signal (sim.md, Receiver), so in-band SNR is unchanged and what a
  row measures is the modem's band against the skirts and the tilt: DQPSK's carrier centres
  span 515.625-2484.375 Hz, the spread modem's MSK chips
  320-2680 Hz (99 % of their power, phy.md). Every row (its last column) and every crossing line names the
  filter, or "none".
- **The output.** One markdown row per rung and SNR: frames decoded, the FER and its 95 % Wilson
  interval, the wrong acceptances (they must stay 0), the mean turbo iterations (over every frame, 0
  for a frame no event reported; a frame that failed reports its attempt at the burst's shape), the
  frames whose chirp rx reported (an event within 0.1 s of the frame's chirp, decoded or not: a
  frame without one was lost to sync, the others to the decode), their channel SNR readings' mean
  power ratio in dB (on fading each frame reads its own fade, so the mean power is what lines up
  with the path's SNR, connect_sweep's test; a missed chirp has no reading), the dial, the clock and
  the first seed; then the receiver's wall time per frame (`rx ms`: every push and the finish) and
  its longest push, the frame's decision (`push ms` its mean over the frames, `push p99 ms` its 99th
  percentile by nearest rank, `push max ms` the worst: the CPU a decode adds to the answer deadline,
  on the machine that ran it). Every input is printed as given. After the table, each rung's 50 %
  and 10 % FER points (`sweep::crossingDb`, `tools/sweep_common/statistics.hpp`, its cases in
  `crossing_cases.csv`): the first crossing
  from the low-SNR side: the first grid point at or under the rate, itself when its FER is exactly
  the rate (an exact hit, on the last point too: 100 failures in 1,000 frames is 10 %), else
  logit(FER) interpolated linearly in SNR between it and the point before, each FER held half a
  frame inside 0 and 1 (paired_outcomes.py's convention, so a point with no failure is not a zero
  FER: with n frames a 10 % point needs n > 5); "below" or "above" the grid when it crosses outside
  it. A curve that falls under the rate and comes back to it crosses at the first fall.
- A row with a wrong acceptance exits 3, as does, with `--require-fer F`, a row whose FER is F or
  more. A malformed command line exits 2 with the usage line: an unknown or repeated option, a value
  that does not parse whole, an OFDM rung, a rung or an SNR given twice (0 and -0, 10 and 10.0 are
  one point), an SNR outside -60..120 dB, a dial past the chirp's +-100 Hz, a clock the cards cannot
  run (`sweep::clockFits`), no frames, seed + frames past 64 bits, 0 or over 64 jobs, a read
  budget that is not three whole sample counts of at most an hour at 48 kHz, or an IF filter
  ofdm_fer refuses (above).
- **What it leaves out against a station**, so a row is a frame sent once at the call's first
  burst:
  - One frame per burst: rung 1's whole burst (its window is 1), the first of rung 2's three and
    of rung 3's six (`engine::dataWindow`). Later members are placed from the chirp by the stride
    and the session's drift model (rx.md, Bursts and Drift), which no row exercises.
  - A fresh receiver per frame: no drift model learned (ratio 1, its span the whole 500 ppm, all
    of which a spread read searches: its row is the worst read), no refused reception held to
    join a resent copy (rx.md, Recovery: joined receptions), so a retried frame decodes below
    these rows.
  - PTT radios, no VOX, no level profile, no IF filter without `--if-filter`, unity receive gain;
    the burst's mark
    UpDown and the expectation naming only the burst sent.
  - What it keeps: the chirp's detection, CFO and timing, the demodulator's own noise and law,
    every shape a station tries before the frame's (their decodes are its CPU) and the CRC's
    acceptance.
- **In CI**: `--self-test` (the Wilson interval on hand-made counts; the IF filter's parse, name and refusal of a
  fifth field, the receiving station's filter alone, and a rung-1 (spread) frame decoded through
  #248's 2.4 kHz filter tilted -6 dB at -10 dB; the judge on
  events built by hand from blocks packed and sealed by wire: blocks under another key or with a
  reserved bit set are no acceptance, another block accepted first fails the frame even when the
  block sent follows, one accepted after the block sent is a wrong acceptance of a decoded frame;
  DQPSK R1/4 at 0 dB AWGN end to end: decoded, its chirp's reading within 4 of its law's standard
  deviations of the plan's SNR, connect_sweep's bound, and the same twice for one seed; nothing
  decoded at -40 dB), a smoke run (DQPSK R1/4 at 10 dB AWGN, 4 frames over two jobs, every one
  decoded), the same for rung 1 (spread) at -10 dB, and command lines it must refuse. The control tests check all three spread frames end to end and reject the retired modem option.

Measured (2026-12-15, v2 at e0bf78b7, macOS, Release; 200 frames a point, seeds 52001-52200, dial
7.3 Hz, 0 ppm), when rungs 1 and 2 were 16-FSK R1/4 and R1/2 (the spread modem's rows: phy.md, R1
verdict, Rung 2 on the spread modem and Measured through rx). The rows are these invocations, each
with `--frames 200 --seed 52001 --jobs 3`:

```
robust_fer --rung 1 --snr-db -16,-15,-14,-13,-12.75,-12.5,-12.25,-12,-11,-10,-9,-8 --fading awgn
robust_fer --rung 1 --snr-db -12,-11,-10,-9,-8,-7,-6,-5,-4 --fading good
robust_fer --rung 2 --snr-db -12,-11,-10.75,-10.5,-10.25,-10,-9,-8,-7,-6,-5,-4 --fading awgn
```

FER (frames failed of 200); in brackets, on Good, the frames whose chirp rx never reported. Every
AWGN chirp was found, down to -16 dB, and no row had a wrong acceptance.

| SNR dB | 16-FSK R1/4, AWGN | 16-FSK R1/4, ITU Good | 16-FSK R1/2, AWGN |
| ---: | ---: | ---: | ---: |
| -16 to -14 | 1.000 | | |
| -13 | 0.920 | | |
| -12.75 | 0.675 | | |
| -12.5 | 0.280 | | |
| -12.25 | 0.045 | | |
| -12 | 0.005 | 0.615 (22) | 1.000 |
| -11 | 0 | 0.455 (16) | 0.780 |
| -10.75 | | | 0.490 |
| -10.5 | | | 0.190 |
| -10.25 | | | 0.040 |
| -10 | 0 | 0.255 (12) | 0.015 |
| -9 | 0 | 0.170 (11) | 0 |
| -8 | 0 | 0.100 (8) | 0 |
| -7 | | 0.050 (6) | 0 |
| -6 | | 0.025 (4) | 0 |
| -5 | | 0.020 (4) | 0 |
| -4 | | 0.015 (3) | 0 |

- **The 50 % and 10 % FER points**: R1/4 AWGN -12.64 and -12.35 dB, R1/4 Good -11.28 and -8.00,
  R1/2 AWGN -10.76 and -10.39. Each AWGN curve falls from 92 % (R1/4) or 78 % (R1/2) to 1.5 % or
  under in 1 dB; on Good the slope is a fade's, 8 dB from 62 % to 1.5 %.
- **Ceilings** (SPEC): Shannon's limit in 3 kHz at the rung's information rate (480 bits on 480
  or 240 symbols of 21.3 ms: 46.9 and 93.75 bps, the chirp aside) is -19.6 dB for R1/4 and -16.6
  dB for R1/2. The R1/4 frame's 50 % point lies 7.0 dB above its limit, R1/2's 5.8 dB.
- **The readings** lie within 0.07 dB of the SNR on AWGN (the chirp leaves at 16-FSK's level, the
  PEP), and 0.07-0.43 dB above it on Good, where the frames whose chirp faded out read nothing.
- **From -5 dB on Good every failure is a missed chirp**, 1.5-2 % of the frames: rx reported no
  event at their chirp; on AWGN no chirp was missed.
- **A clock offset costs R1/4 up to 0.4 dB.** A rung-1 burst has one member, and the drift model
  learns only from bursts of two or more (`sync::ClockTracker::addBurst`), so a call on rung 1
  reads every 10.24 s frame at ratio 1 as here. At 100 ppm (the gates' second rows) -12.75 dB fails
  90 %, -12.5 dB 47.5 % and -12 dB 1.5 % (0 ppm: 67.5, 28 and 0.5 %), the 50 % point at -12.51 dB,
  0.13 dB higher; at 200 ppm -12.5 dB fails 88 %, -12 dB 20 % and -11.5 dB 1 %, the 50 % point at
  -12.21 dB, 0.43 dB higher (`--clock-ppm 100` and `200`, the same seeds).
- **Against the gates.** On AWGN the M2 and M3 gates' -12 dB sits 0.6 dB above R1/4's 50 % point:
  a frame sent once fails 1 in 200 there, and nearly all by -13 dB. The tone ACK on the same scale
  (`ack_probe fer --dial-hz 7.3 --trials 400 --seed 52001`: a genie acceptance, the ACK anywhere in
  a 1.5 s window) fails 5 % at -12 dB, 38 % at -13 and 85 % at -14: below -12.5 dB the data frame
  goes first, at the gate's own -12 dB the ACK loses the more. On Good there is no cliff: at the
  -8 dB gate, R1/4's 10 % point, the frame fails 10 % (8 of the 20 with no chirp found), and the
  ACK 14.8 % (27 % at -10, 48 % at -12); the data frame's 50 % point is 3.3 dB below the gate.
- **Cost**: one thread runs a rung-1 frame (13.5 s of air with the lead and the trail) in 0.44 s of
  CPU on an otherwise idle machine, a rung-2 frame (8.3 s) in 0.27 s, decoded or not (the decodes
  of the shapes tried first cost little next to the air and the receiver's front end). The rows
  above ran at three niced jobs on a shared machine: 2400 rung-1 frames in 8.0 min (0.56 s of CPU
  a frame), 2400 rung-2 frames in 4.5 min (0.33 s).

## station_live

One `StationCore`, Threads, on a real sound card and radio: a v2 CONNECT on the air.
It prints the station's events (with each frame's SNR and CFO readings) as they come.

```
station_live --version | --list | --radios | --self-test
station_live --me VE2ABC --capture NAME --playback NAME [--call W1AW] [--seconds 120]
             [--take-calls 0|1] [--peak 0.5] [--vox-attack-ms 30] [--vox-hang-ms 500]
             [--keying vox|rts|dtr|cat] [--radio NAME] [--keying-port PORT|HOST:PORT]
             [--keying-baud B] [--keying-audio data|mic] [--cat-lines low|high]
             [--cat-port NAME]
             [--command-latency-ms M] [--tx-delay-ms 30] [--ptt-tail-ms 20]
             [--recording-folder FOLDER] [--keep-open 0|1] [--listen-first 1|0]
             [--rx-recovery-ms 20] [--input-latency-ms M] [--output-latency-ms M]
```

- **The app's own settings and card** (app.md): `app::planStation` judges every value and
  `app::Radio` holds the card and the transmit switch, as for every frontend. A radio that does not
  answer its release is said on stderr, and the run exits 1.
- **Checked before any device opens.** An unknown, repeated or valueless option, a number that
  does not parse whole or lies outside its range, a VOX hang plus recovery past the wire's
  2550 ms (with no output latency set, its 30 ms count too), or latencies that would answer later than the protocol's envelope
  (`engine::withinAnswerEnvelope`) exit 2. Both sound devices are named
  in full, as `--list` writes them: neither is guessed from a part, nor taken from the system.
- **Answering is opt-in:** the station answers a call only with `--take-calls 1`.
- **It listens first** (engine.md, Listening first). `--listen-first 0` turns that off, as two
  stations on a virtual cable need: its digital silence is no audio, and the call would fail.
- **Latency.** Unset, the latencies are the app's estimates (app.md, The card's latency).
  The radio's own (its IF filter, its USB codec) is unknown to the station, as on any rig, and
  the protocol's guard absorbs it.
- **A deaf receiver ends the run.** A lost card period or a dropped sample is terminal (the
  receiver never hears again): the tool says so the moment its poll sees it, then ends as below
  and exits 1.
- **The end** comes after `--seconds` or at the first signal (app.md, The TNC, The end). It stops
  answering (`StationCore::takeCalls(false)`), hangs up, and waits up to two minutes for the station
  to settle (`StationCore::settled()`): every command carried out, nothing left to send that can
  still go on the air (a call that was up has had its Disconnect; an answerer's hang-up holds one
  that never keys, link.md, Close), and the card past the radio's last release plus the output
  latency, so the last frame has left the card before it stops. It reports whether it ended cleanly
  and what the card or the receiver lost (bad periods, dropped samples), and exits 0 only when
  nothing was. A second signal cuts what is on the air, releases the radio, and exits 1; so does 15
  s after a SIGTERM or SIGHUP, and 2.5 s after a closed Windows console.
- **Limits** are checked in samples as the station will use them: a VOX hang and recovery that
  sum to 2550 ms can round to one sample over.
- **In CI** (no audio device): `--self-test`, the command line's checks, and `test_station_live`, a
  signal during a transmission with a card and a transmit switch of the test's own.

## cable_station

One station on a virtual sound cable, driven by `app::StationController` as the window's is. Two
of them, each a process of its own, make a call through the operating system's real sound path,
which no simulated card shows: real callback times, two starts, devices opened again and again.

```
cable_station --me N0AAA --capture "BlackHole 2ch" --playback "BlackHole 16ch"
              [--snr-db DB|none] [--seed N] [--record FOLDER]
```

- **A cable or nothing.** Both names must be whole and a BlackHole cable's; anything else exits 2
  before a device opens, and every `start` looks again. It is keyed by VOX: no port opens, and no radio can be keyed.
- **Commands,** a line each on stdin: `start`, `stop`, `abort`, `band wide|narrow` (while off),
  `text TO HEX`, `file TO NAME HEX`, `call TO`, `hangup`, `clock`, `memory`, `quit`. The end of
  stdin quits.
- **It tells** a line a fact on stdout: `power`, `call`, `keyed`, `released`, `item ID ...`,
  `received FROM NAME HEX`, `notice`, `underruns`, `fault`, `refused`. It writes no file.
- **`clock`** gives the audio heard before the newest period, how far that is behind the
  computer's clock since the first one (below 0: ahead), the longest gap between two periods, the station's longest work in one, and the loudest sample.
- **`memory`** gives the bytes the process holds from the allocator (macOS; refused elsewhere).
- **`--snr-db`** adds the simulator's white noise at the card's input, for a peer playing at this
  station's level: the cable itself has none. Without it the noise is 60 dB down, far
  under any rung's need: a cable at rest is digital silence, which a station that listens first
  takes for a missing input. `none` leaves it so.
- **`--record`** writes what the station heard, the added noise included, and what it played, a file
  for every `start` (audio.md, Recording): a call that went wrong can be read again.

## cable_calls

Calls between two `cable_station`s, one after another, for as long as asked: ten minutes is the
usual check. Nothing else may play on the two cables meanwhile.

```
python3 tools/cable_calls/cable_calls.py [--minutes 10] [--seed 1] [--snr-db DB] [--no-restarts] [--log FILE]
```

- **The calls** come in decks of some ten minutes, shuffled, and the first deck is always played
  whole. Each carries one file of random content. Wideband: two new calls, each 30 s or more after
  the last and of 1 B to 60 kB; after each a reply, straight back within 5 s of its end; and one
  that a station leaves half way, by an abort or with its whole process. At 500 Hz: one new call and
  one reply, up to 6 kB.
- **A fault** (`verdict.py`) is content that differs, comes twice, or never comes though the sender
  was told it did; an undisturbed call whose item is not delivered; more or fewer than one end of a
  call at a station still there; any line that has no place in such a call, `underruns` and `fault`
  among them; a card behind the computer's clock by more than 100 ms and 100 ppm; a process that
  ends badly or grows too much. Each is told as it is found with the computer's load beside it: one
  found on a busy machine counts once it also shows on a quiet one.
- **Growth** is the slope of what a process holds from the allocator, less the contents its log
  keeps, read with both stations idle and off the air for 10 s, in wideband, once that process
  has had a call in each band: it takes buffers at the first call in each. The resident memory
  says nothing here: it swings by tens of MB with what the system reclaims. Growth is
  too much beyond 6 MB an hour, a GB a week, by three standard errors. It takes an hour or more with
  `--no-restarts`, by which both processes last the whole run.
- **The verdict** gives the time to connect for each band and kind of call, each process's memory and
  processor share, and PASS or FAIL (exit code 1). No file is written but the one
  `--log` names: every line told, with its time and the load then.
- **The computer** is kept awake while it runs (macOS, `caffeinate -i`); its display may sleep, as an
  operator's does.
- **In CI** (no cable): `cable_calls_verdict`, the rules on lines written by hand.

## chirp_probe

A dual chirp of any geometry through `sim::Path` (`--fading`, `--snr-db` as PEP over noise in
3 kHz, `--cfo-hz`) and `sync::ChirpDetector` at its production threshold. For each SNR one stdout
line: the channel and first seed, the seeds whose strongest UpDown detection lies within
`kChirpMargin` of the truth, that lock's mean and spread in samples, its CFO error rms, and every
other detection. The recording runs 2 s past the chirp, or as long as the detector needs to report
it (a 500 Hz chirp needs more). No files.

```
chirp_probe --snr-db -6,0,6 [--sweep-s 0.125] [--gap-s 0.064] [--band 300:2700] [--fading poor]
            [--cfo-hz 7.3] [--seeds 200] [--seed 1]
```

The geometry defaults to the full wideband chirp's and the channel to AWGN. The command line is
the sweeps' strict one (`sweep::parseOptions`): each option once, every value whole, the seed and
the count as integers (a count of at least one, its last seed within 64 bits); anything else exits
2 before a line (Codex on cut22: a second `--fading` was silently ignored, seeds went through a
double).

`chirp_probe --self-test` (CTest `chirp_probe_self_test`) checks that command line, reproduces sync.md's AWGN row for the
wideband chirp at -14 dB, finds a quarter-length sweep on every seed at 0 dB, and finds the 500 Hz
chirp once, timed within a sample, at 20 dB and 0 Hz.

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
- `--acquire structure [--prior-error-hz E]` (S7, `docs/study/s7_structure`): the frame goes alone,
  with no chirp, at the last start of a reply window of noise (`link::replyWindowStarts()`),
  and the acquired arm finds it with `sync::LtsSearch` at the prior the call's CFO tracker would
  hold, the true dial off by E (|E| <= 10 Hz, inside the LTS pair's unambiguous range at 500 Hz),
  reading the candidates in airtime order until one is accepted, as rx does. No candidate is a
  miss; only candidates away from the frame, a wrong lock. Companions are a structure candidate's
  ghosts, a symbol off. `--acquire short-chirp [--prior-error-hz E]` anchors the frame
  on the short chirp and reads it at that prior (|E| to the short chirp's phantom bound), as rx reads one inside a call: on the seeds of a
  `chirp` run it prices the short lock's timing error. `--place lts` then moves a chirp's
  frame as rx does (`sync::LtsPlacement`; default `chirp`). The outcomes
  columns `acquire`, `place` (`none` for structure) and `prior_error_hz` name the arm; the 33-43 Hz
  tag and the noise exposure are the arm's own detector's.
  The default dial is +7.3 Hz (range ±100), clock offset 0 ppm (±200), first seed 1
  and count 200. Use `--dial-hz`, `--clock-ppm`, `--seed` and `--frames` to vary them.
- Give the clip ratio and integer passes with `--tx-clip ratio,passes` for unit data
  gain or use `--tx-clip off` for zero passes. Both paths apply the same band filter.
  `--tx-clip station` renders each rung as the station sends it (`tx::ofdmAirSettings` at unit
  peak: its held clip and final limit); the outcomes' `final_limit` is 0 otherwise.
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

## s7_placement

One station-rendered wideband burst per seed, a chirpless descriptor and two distinct DATA
blocks. The same padded recording and block phase serve all eight reply windows. The synthetic
call uses stations 1 and 2, call sequence 1, base and epoch zero. The transmitter holds unit
PEP. Divide the real taps at delays 0 and 96 by their Euclidean norm before the common dial
offset. The pairs are (1, 0), (0.45, 0.636) and (0.19, 0.636) for single, resolved and weak.
Noise refers to transmitted PEP over 3 kHz as in sync_cost. No fading or clock error.

The placement transmitter uses `tx::holdUncertified`. A join over the reserved level that
certifies at unit PEP keeps its gain, as it does in the station's stream. Before the study, run
`test_s7_placement_render --only placementMatchesTheStreamAcrossTheGrid` for rungs 4, 7 and 13
and seeds 78901 through 79300. Compare every sample, including the filter lead, before padding
or channel processing. Count missed levels, certified misses, stream stops and non-unit gains.
A stop, gain change or unequal sample fails the check. The short CTest includes a separate
raised DATA member to exercise a certified miss even when the grid has none.

The self-test's shoulder endpoints take the first of seeds 1 to 64 whose pair has its maximum
one sample past D, never a pinned seed: the symbols after the pair enter the statistic there,
and each wire version seals them under its own keys. Faded taps must place the window's last
start, the resolved pair an origin inside the window within the first path's main lobe (at
8 dB it can resolve a sample early), each with the peak held to D from its origin.

An example outside the study, and the positive ends followed by the early control

```
s7_placement --geometry wide --order down-up --tx-clip station --members 2 --rung 4 \
  --snr-db 40 --dial-hz 7.3 --clock-ppm 0 --prior-error-hz 4 --tap-set single \
  --window-starts 72961 --end-offsets 0,24,25,48,72,96,36480,-115 \
  --seed 1 --histories 1 --outcomes example.csv
```

For rungs 4, 7 and 13, priors 0 and +4 Hz off, give each window a fresh `rx::ChirplessBurst`
and prior pool. The prior has the chirp's phantom bound. Advance at the receiver's step with
no competing chirps or cuts. This isolates placement from arbitration. Receiver CPU includes
preparation and the read loop. Total CPU also includes rendering, filtering, the independent
trace, scoring and CSV output. Times are process CPU seconds per window on this host.

Each row identifies the seed, real input fingerprint, input-clock first arrival F, window
and end relative to F. The analytic delay is removed once. A second production scan checks
the cumulative candidate count at every search step. Descriptor attempts form the ordered
prefix counted by the reader, including refused attempts with no event. A discrepancy fails
the run. In each trace, entries are separated by `|`, fields by `:`.

- Candidate fields are raw and supported peak offsets from F, supported score, origin minus F,
  endpoint stand-in flag and descriptor read flag. Counts include primaries and retries for
  these descriptor attempts, and member-zero hypotheses.
- Event fields are H (descriptor) or D (DATA), member index, accepted flag, event start minus F
  and final flag. The recovered hypothesis can move this start. Seen counts include failures.
  Exact requires one event in the slot and accepted bytes matching that slot. Report duplicates,
  wrong acceptances and out-of-range members separately. Include misses in the denominator.
- Read attribution uses the raw maximum. Pair means inside a main lobe of either possible tap,
  ghost means the same one symbol away, noise means the entire pair precedes the transmitted
  samples. Other offsets remain unclassified. Inspect all control reads, including refusals.
  An ambiguous trace gives no clean exclusion. The control bounds a centred maximum only.

`--self-test` pins displaced maxima for three first-path gains, a centred read, the negative
control, byte mismatches and duplicates. The CSV test checks the paired windows and bad inputs.

## lts_null

S7's false-candidate study (docs/study/s7_structure/README.md, False candidates): reply windows
of one scene alone, each searched as rx searches it, counted per window, never per start
(neighbouring starts are correlated).

```
lts_null --seed S [--geometry wide|narrow] [--scene white|silence] [--windows 1250]
         [--outcomes FILE]
```

- **A window.** Its own scene drawn from the child `window W` of the seed (under the geometry's
  and the scene's names): white noise through the simulated radio's receiver (`sim::Receiver`,
  unit noise 20 dB below the card's full scale, no IF filter) or digital silence, then rx's
  analytic filter (`rx::kReceiverAnalytic`) from a fresh state. Before the window's first start:
  the filter's whole response and the search's two pairs of context; no sample or filter history
  is another window's. Both this tool and `sync_cost` take the width from
  `link::replyWindowStarts()`, including the supported round trip. The threshold covers that
  window and the design delay beyond it (sync.md). The CFO prior is uniform in +-20 Hz.
- **Counts.** The peak budget runs from the first start through the last start plus the design
  delay, inclusive. Record the largest statistic and the number of starts at or above threshold
  there. For retained peaks, run `LtsSearch::find` once over the whole recording with the real
  window end. Count reported peaks in the budget after clustering and ghost rejection, even
  when the origin precedes the first start. A late maximum can have a supported shoulder inside
  the budget that a search with an unrestricted end misses. Reads count candidates whose origins
  are in the window as rx finds them with `sync::LtsWindowScan` in 1024-sample steps.
- **Output.** One stdout line per run: the windows with any of each count and the largest
  statistic. Each `--outcomes` row records the geometry, scene, seed, window index, width
  (`starts`), budget (`false_per_window`), threshold, CFO, three counts and largest statistic.
  Both budget and threshold retain enough digits to recover the original values.
- **The report** from `tools/lts_null/summarize.py TABLE.csv...` separates geometry, scene,
  width and budget. Each count has an exact 95 % Clopper-Pearson interval for the fraction
  of positive windows and a 95 % interval for its mean from 10,000 resamples of windows.
  Seed 0 drives sequential conditional binomial draws over the histogram. The sampler jumps
  between successes using geometric waiting times and counts the rarer outcome. It uses
  the same random stream on Python 3.11 and later.
- **Registration.** Add `--registered FIRST-LAST:WINDOWS:STARTS:BUDGET` using the study's
  declared values. Each seed from FIRST through LAST must supply window indices 0 through
  WINDOWS minus one exactly once. A duplicate is an input error. Without registration,
  for other scenes, for mismatched or incomplete groups, or for mixed widths, thresholds
  or budgets within one geometry and scene, the report gives descriptive results and
  explains why it withholds judgment. On complete white noise it rejects at the first count
  whose binomial upper tail at the registered budget is at most 2.5 % (121 of 100,000 at
  0.001, per geometry).
- **Tests.** The report tests cover both tool scenes, mixed and constant histogram resampling,
  binomial moments, a pinned draw sequence, exact limits, and complete and incomplete inputs.
  Synthetic counts model the 40-seed split at each width without running the calibration.

## render_bound

S4a's measurement of T (engine.md, Turn timing): how long after a key-down's decision its frames
are ready to play, from dispatch until Playout holds the audio (the render, the key-down's buffer
and `submit`). In S4a a job renders whole, so its first safe prefix is the whole job and nothing
is published later. It times the render on a quiet desktop; it does not by itself bound a station's
render, which the Pi scaling below stands in for until the Pi is timed.

```
render_bound [--first-seed 75401] [--seeds 200] [--geometry both|wide|narrow]
             [--keying both|ptt|vox] [--rung N]
```

- **Cases.** Wideband OFDM rungs 4-13 at the call's window (`engine::dataWindow`), 500 Hz rungs
  4-13 at two and four members (four is a transmitter stress case), robust rungs 1-3 at the call's
  window by the direct path. Each under PTT and under a 500 ms VOX attack (its lead-in rendered
  in front, as StationCore does), and in both chirp orders (a burst's mark).
- **Cache.** Each OFDM job is timed from an empty cache (what a rung move leaves) and with its head
  and members rendered ahead as `renderAhead` does; the two audios must match sample for sample.
- **Jobs.** A call's DATA bursts, encoded as `DataSender` encodes them: each member a file's bytes
  (uniform, as a compressed file's are) behind its header, sealed under the call's key and
  through the rung's code; the descriptor as the sender builds it. The file depends on the seed,
  geometry, rung and member count, so a seed's arms (keying, order, cache) render the same frames.
- **Output.** One markdown row per case and cache: mean in ms, p99 by nearest rank and maximum in
  integer ns over the seeds, and the R its maximum gives under #274's provisional rule,
  `R = ceil(T x 911808/5375) + 759` (the largest matched Pi 5 / desktop decode mean ratio, x1.6
  for throttling, x48 samples per ms, plus the Pi's pass jitter), against the 27,488 samples the
  slowest station's envelope leaves. Then the worst hot and the worst cold case with their R.
- **Exit.** 1 if any cold/hot pair played differently, 2 on bad options or a selection with no
  case (`--geometry narrow --rung 1`).
- **Running it.** One thread, Release, on a quiet machine: its times are wall-clock. The
  registered run is seeds 75401-75600 (`--seeds 200`), protocol on the S4a PR before it ran.

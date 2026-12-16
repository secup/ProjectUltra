# Robust call frames on the spread modem

## Decision

Should CONNECT, CONNECT_ACK and DISCONNECT move together from 16-FSK to the spread modem?
Compare their first transmissions in isolation. The test covers acquisition, decoding, wrong
acceptances, noise-only listening and receiver time. Retries, a complete call, station
identification, DATA and the ACK tones are outside this decision.

Since batch 22 (`dd33d066`), DATA rungs 1 and 2 both use spread.
These three control frames are the last 16-FSK and DBPSK use in the active ladder.
The decision therefore also determines whether to retire 16-FSK entirely.
Keep both arms and all gates below unchanged.

A SWITCH recommendation sends one follow-up pull request directly to review under the
usual gate. Move CONNECT, CONNECT_ACK and DISCONNECT together to spread.
Remove the 16-FSK and DBPSK modems, their catalog and cost rows, and their modem-specific tests.

### Scope and KEEP (Windows owner's notes)

- The tone ACK stays, its peak control re-keyed from 16-FSK's to the ACK's own, derived
  (`tx/ack_tx.cpp:26`).
- `engine` controlShapes become spread's control shapes (`station_core.cpp:29`).
- `session/call_control`'s opening modulation and reply timeout move to spread's control
  lengths (`call_control.hpp:201`, `.cpp:77`, `.cpp:291`).
- DBPSK's peak entry goes with it (`robust_clip.cpp:195`).

Retain equivalent control coverage on spread. Rung 3 and its DQPSK modem stay unchanged.
Keep both modems in the study build. A HOLD or an inconclusive result leaves them in place.
The M2 and deadline checks below still apply before any product change.

Freeze the study on the tested whole-byte control code before collecting data.
The reference implementation is `e3bc7977` (the same tree as `08c53542`). Record its
verified revision and the final study commit and tree, including the active DATA catalog,
decoder cost table and waveform mask. Merge subsequent agreed changes before that record.
The desktop campaign follows the rung-two study. Run the Pi gate separately.

## Two arms

Use the same Release build of `robust_fer` in both arms. Select `--modem fsk16` or
`--modem spread`. Only the two 16-FSK control entries in `engine::stationShapes` change.
Keep DBPSK and every DATA shape in both arms. The receiver orders its search by actual
duration. Keep the transmit peak, wide dual chirp, path, sound cards, lead and trail
(48,000 samples each), call policy and other waveforms fixed.

Use production `tx::controlCode`, `tx::controlTxFrame` and `tx::renderJob`. The code needs
the fewest whole symbols or spread blocks that also fill whole bytes and reach the family's
648 or 1296 coded-bit floor. Verify code validity, block round trips and rendered lengths
against `tx::robustFrameSamples` before the campaign.

| Frame | Information bits with CRC | 16-FSK bits / symbols | Spread bits / blocks / symbols |
| --- | ---: | ---: | ---: |
| CONNECT | 320 | 1296 / 324 | 1344 / 96 / 288 |
| CONNECT_ACK | 320 | 1296 / 324 | 1344 / 96 / 288 |
| DISCONNECT | 160 | 648 / 162 | 672 / 48 / 144 |

Spread has 11.1% less payload airtime. At equal mean power its payload energy difference
is 10 log10(8/9), or -0.51 dB, excluding the common chirp and tail. Keep that disadvantage
in the comparison. A narrow loss still counts. Testing equal airtime across the family
would require a separate registration after DBPSK removal.

## Frames and verdicts

Use `--control connect`, `answer` and `disconnect` as three separate strata. VE2ABC calls
W1AW. The answer travels in reverse and the caller sends the disconnect. Both stations
announce 100 ms deaf time. Use the catalog's robust waveform mask, no forced rung, and a
16-bit sequence from each seed's information stream. Pair the complete wire fields and
pair key across arms.

Each trial starts a fresh receiver with `engine::callExpectation` and the station's
acceptance. Supply no known bits or expected shape. Use `engine::kSlowestStationDecodeCosts`
including all per-modem rows and the 18,144-sample decode bound. Revalidate the budget
if the production costs change.

- First contact must pass `wire::firstContactAccepts`, including address, key and parse.
  For peer controls apply the pair key, open the block and parse it. Count key-valid parse
  rejects separately.
- Success requires the first wire acceptance during live playback to match the entire
  sealed block sent, including sender, destination, kind, sequence and body. Every other
  accepted block that differs counts as wrong, even after success or at finish. Track
  repeated copies separately. A decision only at finish cannot rescue a live failure.
- Keep every trial in the denominator. Record chirp events, missed chirps, failed decodes,
  rejected blocks, live and finish acceptances, wrong events, affected trials and extra
  acceptances. Keep per-trial CSV output and paired `--outcomes` for signals. Preserve
  the rows even when the tool flags a safety failure.

## Paired signal grid

Use `--seed 72001 --frames 500` at every point in both arms and all strata. The same
500 seeds, 72001 through 72500, recur across all conditions and levels. The level is
transmitter PEP over noise in 3 kHz. Default dial separation is 7.3 Hz, clock offset
zero and no IF filter. Apply just the impairment in each row.

| Condition | Channel options | SNR grid in dB, inclusive |
| --- | --- | --- |
| AWGN | `--fading awgn` | -18 to -10 by 1 |
| IF tilt -6 dB | `--if-filter 300,2700,150,-6` | -18 to -10 by 1 |
| IF tilt +6 dB | `--if-filter 300,2700,150,6` | -18 to -10 by 1 |
| Clock +250 ppm | `--clock-ppm 250` | -18 to -10 by 1 |
| Clock -250 ppm | `--clock-ppm -250` | -18 to -10 by 1 |
| Dial 60 Hz | `--dial-hz 60` | -18 to -10 by 1 |
| ITU Good | `--fading good` | -16 to -2 by 1 |
| ITU Moderate | `--fading moderate` | -16 to -2 by 1 |
| ITU Poor | `--fading poor` | -16 to -2 by 1 |

This gives 99 initial points per stratum and 297,000 transmissions. Record the commands,
toolchain, binary and file digests, every seed and failures. Check completeness and pairing
before examining results. No discarded runs, substitutions or extra grids.

For each stratum and condition, read both arms' original S10 and S50 point estimates
with `--exact`. If any is open below the grid, add levels 1 and 2 dB below. If any is
open above, add levels 1 and 2 dB above. Use both triggered edges together in one
invocation per arm, both arms on the same 500 seeds. Recompute with the entire extended
grid. No second extension. A point still open holds the decision for review.

## Analysis

Use the analyzer at `0243d1fa79a3b8fa85242d96c992cb0436b75791` for all calculations.
Verify both files with LF line endings before collecting data.

| File | SHA-256 |
| --- | --- |
| `tools/ofdm_fer/paired_outcomes.py` | `069a4ed899e972cde864559286df5fa350343699bc528907b06549d440ec09d5` |
| `tools/sweep_common/sweep_statistics.py` | `814af4bbe356bde56d378fbc99c9fbccdf94bd9c1eafeb4a77645f7de1f08f68` |

Hash the raw 18-column outcomes as written. For these control trials both reading fields
(`bit_information` and `carrier_snr_db`) must be empty on every row. As a preflight check,
feed the reader paired synthetic fixtures from both writers. Require the same pairs and
exact S10 and S50 results for 16 columns and 18 columns with empty readings. Keep all
columns in the study files.

For each paired curve run `paired_outcomes.py` with
`--arms fsk16 spread --by tx --state 68801 --shift --fer 0.1 --exact` and again at 0.5. For each
stratum use `--joint` with Good, Moderate and Poor in that order in place of `--shift`.
Each input to the joint analysis contains both arms of one complete curve. Keep the same
state for the joint analysis.

S10 and S50 are the first crossings in increasing SNR order of 10% and 50% frame error
rate. Interpolate linearly in logit space with the half-frame hold at the endpoints.
Do not force monotonicity. Gain is 16-FSK minus spread in dB, positive in favour of spread.

Use 10,000 paired whole-seed draws with replacement from SplitMix64 state 68801.
This state only generates resampling indices. Reuse the same draw indices across the
panel. Compute the equal-weight fading mean inside each draw. Retain open draws as ranges.
Report both thresholds, gains and nominal 95% bounds using rank 250 of the minima and
9750 of the maxima. These intervals do not provide simultaneous coverage.

## Noise-only listening

Run `--control listen` for first contact and `--control peer` for a known peer on each
arm with `--seed 72501 --frames 1500`. Use an unkeyed transmitter and normal receiver
noise. Every trial starts independently and delivers exactly 60 seconds of receiver input
after the virtual card's silent prefill. Pair the same 1500 seeds through 74000 across
states and arms. Count chirp events, decoded events, parse rejects, accepted controls
and phantom CONNECTs separately, including finish.

Require zero accepted controls in all four groups. With zero events the exact one-sided
upper bound on the probability of any acceptance in a fresh simulated window is
`1 - (0.05/4)^(1/1500)`, rounded up to 0.002918. Bonferroni gives simultaneous 95%
coverage for the four groups. Make no lifetime or per-hour extrapolation.

## Receiver cost and final rule

On a Raspberry Pi 5 in Release, follow the read-only timing method of #240. Use seeds
72001 through 72040 again for timing only. Measure short DISCONNECT first and both long
frames on each modem. Use AWGN at -16.5 and -13.5 dB, AWGN at -16 dB with +250 ppm,
and Good at -13 and -11 dB. Run one thread per process, cold and then four processes
under simultaneous load. Record clocks, temperature and throttle status. Repeat a whole
invalid throttled batch. Keep other Pi jobs separate.

Control shapes allow one decode per hypothesis. Additional demapping passes are
inapplicable. Report all competing reads, longest live push, deciding push, first live
decision latency and finish separately. Give maxima, p99 and means. A multi-read push
cannot establish the time of a single read. An unexercised path gives no bound.
Charge each measured row `ceil(worst loaded ms * 48 * 1.6)` samples. Reads and allowed
work must fit the pinned per-modem costs and the 18,144-sample envelope, including the
loaded deciding push at the shipping cap. An overrun needs review and a fresh budget
check. Desktop timing cannot clear the Pi gate.

Recommend the combined switch only if all of the following hold.

1. The lower endpoint of each of the three fading-mean S10 gains exceeds 0 dB.
2. Every one of the 27 individual S10 lower endpoints exceeds -0.5 dB.
3. Both arms have zero wrong acceptances, zero finish-only successes and clean noise checks.
4. The Pi gate passes and all required evidence is available.

Use unrounded bounds. S50 is secondary. Report split outcomes by frame kind without
selecting a subset. Hold any safety anomaly, inconclusive bound or missing evidence for
review. The end-to-end M2 gate and call deadlines remain mandatory before a product
change. This experiment alone does not authorize removing a modem.

## Resource estimate

From the prior replay, allow about 122.4 worker-hours for signals, 11.0 for noise and
0.82 per extended edge (zero through 54). That is about 4.2 to 5.6 hours on 32 workers
plus overhead. These estimates are for scheduling only.

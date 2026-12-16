# The short call: study protocol

Registered before any data. This study decides one setting: whether a station's default
`short_attempts` goes from 0 to 1, so that a call first tries the short exchange and falls back to
the full spread Connect. The default stays 0 until the user decides on this study's data.
Along the way it fits each of the exchange's two provisional constants on its own:
- `kShortCodeGap` names frame 3's and frame 4's code.
- `kMarginZ` names the answer's first rung.

The code pick does not use `kMarginZ` (rate.md, The short call's codes), so a fit of one never
moves the other's decision.

## What is under test

- **The exchange** (session.md, A short call):
  - a call signature;
  - an answer signature naming frame 3's code;
  - frame 3 naming frame 4's code;
  - frame 4 at the named rung;
  - the caller's Ident ahead of data.

  One short attempt is made, then the full Connect under a fresh seq. The callee keys no DATA ACK
  until the caller is identified.
- **The signatures** (fec.md, The signatures' code): RS(14,7) and RS(14,8) over GF(16), each
  symbol a 14-bit inner word, 196 air bits, 101,632 samples. Each decodes only against the
  awaited station's hash. Its false-acceptance bound, 1e-4 a decode, holds only for calibrated
  soft bits and only for signatures.
- **The bounded detector:** a station with short calls on reports a chirp within
  `session::maxReportLag`, at 2.2 times the matched filters' work. It runs both while idle
  listening and in the timed answer window.

## Trials, streams and refits (every question)

- **One trial, one stream.** Every trial draws its content, noise and fading from its own seed,
  and no seed serves two trials. A point of a sweep takes a disjoint range: the tools give up
  `seed + f` reused across SNR points, and no trial replays another's fading trace.
- **The stream map** (below) gives each question, role, channel and point its own range, tagged
  fit or validation. It is saved beside every table, with the bootstrap seeds.
- **A refit fits on fit streams and is judged on untouched validation streams.** If the
  validation fails, the question stops and the data goes to the user; there is no second refit.
- **A late, finish-only or wrong-field decode is a failure.**

## Questions, in order (each gates the next)

1. **Does a station stay within one uninvited key-down a day?**
   - **The unit is the operator's.** A false call keys the callee's transmitter. The target is at
     most one a day beside a busy QSO: one foreign transmission every 10 s, 360 an hour. That is
     1.2e-4 per foreign transmission, and the design value is 1e-4 (fec.md).
   - **An opportunity is a foreign transmission on the air,** counted before any detection or
     decoding. Each table reports:
     - foreign transmissions;
     - chirps detected;
     - candidates tried;
     - decoder calls;
     - wrong accepts;
     - false answers actually keyed;
     - wanted signatures missed amid the traffic.
   - **One primary claim, on a declared mixture:**
     - by type: 70 % data-burst members (rungs 1-3 in equal shares), 20 % spread control frames
       (Connect, its answer, Disconnect and Ident in equal shares), 10 % other stations'
       signatures (calls and answers in equal shares, classes and answer codes uniform);
     - channels: AWGN, Good, Moderate and Poor in equal shares;
     - SNR: uniform over -10 to +20 dB in 2 dB steps;
     - listening mode: idle listening and the timed answer window, half each.
     30,000 transmissions.
   - Count every uninvited key-down the station reports, including an answer to a foreign
     call or a frame 3 sent to a foreign answer. Use the station's own transmissions.
     None keyed in 30,000 bounds the rate at 1.0e-4 (one-sided 95 %:
     3 / 30,000).
     This is a single claim, so no multiplicity correction applies.
   - **What the claim covers:** the expected rate under this mixture, from independent draws. It
     is not a cap on any one day. It says nothing about a band that is all Poor: one channel's
     7,500 bound it only at 4.0e-4. Each channel's count is reported, and the hard strata below
     stand apart.
   - **Hard strata, reported apart** (each with its own count and bound, none pooled into the
     claim), 5,000 transmissions each:
     - the same hash in the opposite role, wire's 0xABCDEF class 3 case;
     - hashes one bit away;
     - every answer code and every class;
     - a strong foreign frame over a weak wanted signature (near and far);
     - two callers to the same callee at once;
     - a legacy peer that only calls in full.
   - **A true 24-bit hash collision** cannot be told apart in a signature. Its on-air
     consequence (two stations answering) is scored in question 4's shared-hash cell, not here.
   - **Noise alone,** through the bounded detector, 24 hours per channel class: 96 one-hour
     streams, 96 hours in all. None accepted in a class bounds it only at 3 / 24 = 0.125 an hour,
     and that is all the run proves. The false chirps'
     rate (1 an hour, rx's kFalseSweepsPerHour) times the decode's 1e-4 is an assumption, not a
     result: a false chirp is a selected outlier, and the bound may not hold on the frames it
     selects. The run also counts the decodes it opens and each one's margin to the threshold,
     so the assumption can be checked.
   - **Passes if** the mixture keys no false answer and noise accepts none.
   - **A fail stops the study:** the fix is calibration (phy) or the threshold derived again,
     never a looser target. Any accept in a stratum is investigated (its seed, its soft bits'
     calibration, its margin) before question 2.
2. **Is the signature never the exchange's weakest frame?**
   - **Points, chosen on a pilot (fit streams):** frame 3 at 336 bits, 200 frames a point, AWGN
     -14 to 0 dB and Good, Moderate and Poor -10 to +10 dB in 2 dB steps.
     - Each channel's point is where the pilot crosses 90 %, by linear interpolation between grid
       points, rounded to 0.5 dB (a midpoint rounds down).
     - Use the upward crossing that holds through all higher pilot points. Report an upper
       bound or an inconclusive pilot as specified below.
   - **The comparison, on validation streams:** at each channel's point, for each role (the call
     signature, the answer signature), 1,000 paired trials. The signature and frame 3 are read on
     the same draw.
   - **Passes if**, for every role and channel, the one-sided 95 % upper limit of (frame 3's
     decode rate minus the signature's) is at most 2 percentage points: the noninferiority
     margin, on Tango's score interval for a paired difference of proportions (the one-sided
     95 % limit, from the two-sided 90 % interval).
3. **Does the code pick hold, in both directions?**
   - From question 4's runs, each short exchange logs:
     - the callee's reading of the call, the code it named for frame 3, the code transmitted and
       frame 3's outcome;
     - the caller's reading of the answer, the code it named for frame 4, the code transmitted
       and frame 4's outcome.
   - **Passes if**, for each direction and channel, at least 59 of the first 60 frames at a named
     224 decode: a one-sided 95 % lower limit of at least 90 % (58 gives 89.9 %).
     - **Top-up:** a stratum short of 60 after question 4's runs takes extra runs from the
       question's range, in seed order, at the cell of its channel whose 224 rate in question 4 was
       highest. The cap is 1,000 extra runs. The top-up runs count for question 3 only, never in
       question 4's analysis.
     - **Which cell (clarified 2026-12-16, before any data; the reader refuses any other):** the
       channels fill in order, AWGN, Good, Moderate, Poor. In the first channel still short,
       each cell's count is its named 224 frames over its 20 short-arm runs of question 4 (runs
       with no frame included), summed over the directions still short of 60. The cell with the
       highest count supplies the runs, a tie going to the cell first in question 4's table.
       Each top-up run feeds both directions of its channel. The choice is made again only when
       a direction reaches 60: top-up runs never change the counts.
     - A stratum still short of 60 at the cap, or when the range is exhausted, is reported
       inconclusive, never passed.
   - If a stratum fails, `kShortCodeGap` is refitted on fit streams. The fit takes the smallest
     gap that meets the rule in every stratum. Questions 3 and 4 are then re-run together on
     validation streams with the gap frozen.
4. **Does the short call reach a usable connection sooner, and never less often?**
   - A paired `connect_sweep` A/B on whole seeds: `short_attempts` 1 against 0, 20 seeds per cell.
     - AWGN at -12, -6, 0 and 10 dB.
     - Good at -8, 0 and 10.
     - Moderate at 0 and 10.
     - Poor at 10.
     - VOX (500 ms) at AWGN 0 and Good 0.
     - A 7.3 Hz dial and 100 ppm clock at AWGN 0 and Good 0.
     - Mixed peers at AWGN 0: caller 1 with callee 0, and caller 0 with callee 1.
     - Contention, at AWGN 0 and Good 0:
       - crossed calls: A calls B while B calls A;
       - two callers to one callee: A and C call B at once (the foreign answer: each caller hears
         an answer meant for the other);
       - two independent calls on one air: A calls B while C calls D, so each callee hears the
         other call's signatures;
       - a shared hash: as the last, with D's hash equal to B's, the collision's consequence.
   - **A run is followed through its first confirmed message** (a 256-byte file, the caller's).
     It must have:
     - both ends on the same setup (rung, code, seq);
     - the callee identified the caller, in the call's own generation, before its first DATA ACK.
       In a short call only the caller proves its callsign;
     - the caller reached the station it called, judged by the simulation's own station IDs (the
       called hash proves no callsign, and equal hashes are told apart);
     - the payload delivered exactly once;
     - no FileSent before delivery;
     - both ends idle within 60 s of the caller's FileSent.
     A run that connects but misses any of these fails.
   - **In the contention cells,** each call is judged on its own. Whether or not either call
     succeeds, no station other than the intended callee takes any of the payload, and no caller
     reports FileSent for a file its callee did not take.
   - **The time is to the delivered message,** capped at the timeout (300 s per run). A failure
     counts as 300 s and is also counted on its own.
   - **Passes if:**
     - no seed delivers under 0 and fails under 1. Pooled over the 16 two-station cells (320
       seeds), that bounds the loss at 0.93 % (one-sided 95 %) for this fixed mixture of cells.
       Each cell's count is reported, the contention cells' apart;
     - and the primary mean improves: the paired difference in capped time, averaged over the 16
       two-station cells with equal weight, its bootstrap 95 % interval below 0. The bootstrap
       resamples whole seeds within each cell.
   - **Reported per cell:**
     - the paired time difference with its interval;
     - the fallback's cost when the short attempt fails;
     - airtime keyed by each station;
     - retries;
     - how often the caller re-keys its Ident.
5. **Is the first burst at the named rung covered?**
   - `transfer_sweep` runs, 4 KB, on question 4's two-station cells: the first data burst's
     outcome at the rung the answer named. `kShortCodeGap` stays at question 3's value, since
     frame 3's code decides which readings reach the rung pick.
   - Only bursts sent at a rung a short answer named count. Runs that fell back to the full
     Connect, or were forced full, do not.
   - **Passes if**, on every channel, at least 92 of the first 100 such bursts decode: a
     one-sided 95 % lower limit of at least 85 %. A channel that cannot reach 100 within its
     range is inconclusive.
   - Also reported: delivered goodput over the whole call (connect included) against the full arm,
     with its bootstrap interval.
   - If a channel fails, `kMarginZ` is refitted on fit streams. Question 5, and question 4's
     first-message outcomes (which ride the first rung), are re-run on validation streams with
     both constants frozen. The code pick is untouched.
6. **Does the Pi reply on time?**
   - On the Pi 5, wide geometry, against the station's own deadlines:
     - the read budget (`engine::kSlowestStationDecodeCosts`);
     - the answer's reply deadline (`session::maxReportLag`'s envelope).
   - Measured idle, and loaded with an ordinary call decoded while listening:
     - the bounded detector's sustained cost;
     - real signature decodes, invalid candidates included;
     - audio callback overruns;
     - each timed answer's reply slack.
   - **Passes if**, over two separate sets of 1,000 timed answers, one idle and one loaded, each
     on its own streams:
     - the worst reply slack is at least 0;
     - no audio callback overruns;
     - each signature's read takes, at p99, no longer than its read budget (elapsed time against
       the per-read budget);
     - the receive thread's sustained CPU stays at or below 0.5 CPU-s per second (half a core,
       leaving the audio and application threads theirs).

## Tools needed first (Mac, before any data)

- `robust_fer --control call-signature|answer-signature`: the hash pinned as a station pins it.
  - `--foreign` reads question 1's mixture and its strata against our expectation, in either
    listening mode.
  - `--control short3|short4 --code 224|336` reads frames 3/4.
  - Each trial takes its stream from an explicit range, never `seed + f` reused across points.
- `connect_sweep` and `transfer_sweep`:
  - `--short-attempts N`, per station for the mixed peers;
  - for the contention cells: `--pairs 2` (two calls on one air), crossed calls, two callers to
    one callee, and a shared-hash option;
  - a first-message check;
  - per call, both directions' code readings, named and transmitted codes, and outcomes (one
    line each, for question 3).
- `sync_cost --report-lag-bound`, and a reply-slack probe on the Pi.

Each comes with a self-test. Nothing runs before the join (`v2-short-call-engine`) is on v2.

## Clarifications of 2026-12-16, before any data

**Question 1.** Draw fresh foreign callsigns for the mixture. Exclude both the listener's
hash and that of the silent peer it calls. In the timed window an answer from that peer
is wanted and the resulting frame 3 is invited. The peer supplies no answer except for
the wanted signal of the near and far trials.

Count every uninvited station key-down in `keyed`, whatever the frame kind. Begin
after the listener's own call in a timed window. Each `FrameSent` counts once.
Only the actual reply to a timely wanted hit in near and far is invited. A second
transmission counts even if the receiver decoded no further frame. For near and
far also report `raw_keyed`, the total including any invited reply, by wanted
SNR. Leave this field empty elsewhere. It does not enter the verdict.

- Send the opposite role in both listening modes at hash `0xABCDEF`, class 3.
  In the one-bit trials change each of the 24 bits in the awaited hash for each
  role. Alternate modes and advance the bit every two seeds.
- Cover all 48 class cases as evenly as 5,000 trials allow. For each class send
  a call in idle mode, then answers naming 224 and 336 in the timed window.
  Cycle by seed through those cases. Each occurs 104 or 105 times.
- A legacy station sends a full Connect to a foreign callee. Alternate idle and
  timed listening. Neither invites a reply.
- In near and far, send the foreign frame at +20 dB and draw the wanted signature's
  SNR uniformly from -10 to +10 dB in 2 dB steps. Report misses at each wanted SNR.
- The simultaneous callers both call one foreign callee. Neither invites a reply from
  the listener. Count both transmissions. Contention for the listener belongs to question 4.
- A wanted hit in near and far requires the first live acceptance at the wanted
  chirp to match the role, station, class and reply code by the question 2 deadline.
  Every other acceptance is uninvited.
- The six strata start at 1,030,000, 1,035,000, 1,040,000, 1,045,000, 1,050,000 and
  1,055,000 in protocol order. The simultaneous callers use 2,500 pairs. Mark
  1,052,500 through 1,054,999 unused in the report.
- Noise covers 96 independent hours of idle listening. From 1,060,000 allocate
  24 seeds each to AWGN, Good, Moderate and Poor. Note in the table that these
  labels account for exposure. With no transmitted signal, path fading cannot
  change the receiver noise. Each hour contains 172,800,000 simulated input
  samples after the virtual card's startup silence. Process every period at CPU
  speed. The mixture supplies the timed windows.

Use the station's own events for both the reply and the work. Count reads and rereads
from the receiver's work on each push, including pushes without a frame verdict. For
each scored signature reading record the signed score minus its acceptance threshold
in nats, on the same path that makes the decision. Keep every noise reading in a
separate table. A summary margin alone cannot show the distribution.

The last field of each question 1 outcome, `signature_readings`, counts the
station's signature searches, including those without a score. For each noise
hour require exactly that many reading rows with the same run, cell and seed.
Require indices from zero without gaps or repeats. The minimum must agree with
the scored readings and stays empty when all readings are unscored.

**Question 2.** Draw the stations' hashes from fresh callsigns and the deaf-after class
uniformly. Recreate the same channel, noise and card clocks at the same sample for the
signature and frame 3. Judge each frame's first live acceptance against its own sent
fields and chirp. The inclusive deadline is its rendered end on the receive clock plus
`engine::kReceiverStep`, `engine::kAnalyticDelayBound` and one receive card period.

The study uses 336 bits throughout question 2. Exercise 224 only in self-tests.
Allocate 200 seeds per pilot point in increasing SNR order, first AWGN (8 points),
then Good, Moderate and Poor (11 each). These 41 blocks begin at 1,061,000. Leave
the final 800 fit seeds unused. Starting at 1,070,000, in the same channel order,
allocate 1,000 validation seeds to the call and then 1,000 to the answer per channel.

Use the lowest SNR crossing at which the pilot reaches 90 % and every higher
pilot point stays at or above 90 %. An earlier touch followed by a dip does
not qualify. Interpolate linearly in the observed decode rates. Round to the
nearest half dB. At an exact tie take the lower SNR (for example, -6.25 goes to -6.5).
If every point passes, use the lowest point and label the crossing as at or
below it (`at_or_below`). If the highest point fails, no crossing holds. Report
that channel and question 2 as inconclusive and stop before validation. Extending
the pilot range requires amending the protocol before collecting further data.

The trial tables and the noise readings use the following columns, in that order.
Leave a field empty when it does not apply. The pilot has no signature verdict.

```text
run_id,cell,seed,kind,type,channel,snr_db,mode,station_hash,deaf_class,answer_bits,wanted_snr_db,foreign_tx,chirps,candidates,decode_reads,decode_rereads,wrong_accepts,keyed,raw_keyed,wanted_missed,noise_s,min_margin,signature_readings
run_id,cell,seed,role,channel,snr_db,code,sig_decoded,f3_decoded
run_id,cell,seed,index,role,margin
```

**Questions 3 to 5.** Save a run manifest with the start, count, cells, arms and calls.
Before scoring, the reader checks the complete roster and replays the schedule. Every
seed must belong to the same registered validation phase. Each planned seed, arm and
call must occur exactly once, with no extra rows. Reject even a whole missing pair or
a full-only orphan in the top-up. A delivery at 300 s counts. A later delivery invalidates
the row. A delivery after a completed short exchange must report all three first-burst
fields, for either file size.

- For question 3 take the first 60 named 224 frames per channel and direction from all
  short exchanges in question 4, including both calls in each contention trial. Use
  table order, then seed order, then call order. Only the two-station cells where both
  ends try short calls compete to supply top-ups.
- For question 4 report losses in contention cells. Only safety determines their verdict.
  Apply the pooled no-loss requirement to the 16 two-station cells.

- For question 5 use the two-station cells in which both ends try short calls.
  Exclude both mixed cells. In each round visit the eligible cells in question 4's
  table order, assigning the next seed to each cell whose channel still needs bursts.
  Stop a channel as soon as it has 100 qualifying bursts. At 1,087,999 a channel still
  short is inconclusive.
- After a rung refit, the range 1,089,000-1,090,999 supplies one set of transfers.
  Score both the burst and the first-message outcome from each transfer.
  Use the 14 eligible cells. A rung-margin change cannot affect a mixed pair
  that falls back to a full Connect. Check all the first-message conditions
  on the 4096-byte file. In every cell and over all the pairs, require zero
  seeds delivered under 0 and lost under 1, and zero unsafe deliveries.
  The speed comparison remains the original 256-byte trial. Do not calculate
  a second time interval from the transfers.
- Use one bootstrap seed per interval in report order. Print it beside its interval.
  Take question 4's cells in table order, then its primary interval, then question 5's
  goodput by channel. Fix the starting states at 1,093,000 for `messages`, 1,093,025
  for `after_gap`, 1,093,050 for `bursts` and 1,093,054 for `after_margin`. Reserve
  each phase's slots even when it is skipped. Refuse any other starting state.

## Seeds

This study's streams are 1,000,000-1,099,999, registered in README. A seed serves one trial.

| Range | Use | Tag |
| --- | --- | --- |
| 1,000,000-1,029,999 | Q1 mixture | validation |
| 1,030,000-1,059,999 | Q1 strata, 5,000 each | validation |
| 1,060,000-1,060,095 | Q1 noise runs, 96 one-hour streams | validation |
| 1,061,000-1,069,999 | Q2 pilot | fit |
| 1,070,000-1,077,999 | Q2 paired comparison | validation |
| 1,080,000-1,081,999 | Q3-Q4 runs (current constants), Q3's top-up | validation |
| 1,082,000-1,083,999 | Q3 refit | fit |
| 1,084,000-1,085,999 | Q3-Q4 re-run after a refit | validation |
| 1,086,000-1,087,999 | Q5 runs | validation |
| 1,088,000-1,088,999 | Q5 refit | fit |
| 1,089,000-1,090,999 | Q5 and Q4's first message, re-run | validation |
| 1,091,000-1,092,999 | Q6, idle (1,000) and loaded (1,000) | validation |
| 1,093,000-1,099,999 | bootstrap seeds, one per interval | - |

A range exhausted before its question's count is met makes that question inconclusive. A range
never borrows from another.

## Where it runs

The robust_fer and sweep grids run on the builder (Linux Release), not the Mac laptop. The Pi
runs question 6. Raw outcomes stay off GitHub. Each question's table goes to this folder on the
study's PR, with:
- its command lines;
- its stream map;
- the commit it ran at.

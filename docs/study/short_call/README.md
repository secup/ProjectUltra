# The short call: study protocol

Registered before any data. This study decides one setting: whether a station's default
`short_attempts` goes from 0 to 1, so that a call first tries the short exchange and falls back to
the full spread Connect. The default stays a user decision: this study supplies the data for it.
Along the way it refits the two provisional constants the exchange runs on:
- rate's `kShortCodeGap`, which names frame 3's and frame 4's code;
- rate's `kMarginZ`, which names the answer's first rung.

## What is under test

- **The exchange** (session.md, A short call): a call signature, an answer signature naming frame
  3's code, frame 3 naming frame 4's, then frame 4 at the named rung, and the caller's Ident ahead
  of data.
  - One short attempt, then the full Connect with its own attempts, under a fresh seq.
  - The callee keys no DATA ACK until the caller is identified.
- **The signatures** (fec.md, The signatures' code): RS(14,7) and RS(14,8) over GF(16), each
  symbol a 14-bit inner word, 196 air bits, 101,632 samples.
  - Each decodes only against the awaited station's hash. Its false-acceptance bound, 1e-3 per
    decode, holds only for calibrated soft bits.
- **The bounded detector:** a station with short calls on reports a chirp within
  `session::maxReportLag`, at 2.2 times the matched filters' work.

## Questions, in order (each gates the next)

1. **Is the false-call bound real on the spread modem?**
   - The bound is ln(candidates / 1e-3) nats on calibrated LLRs. The spread demodulator's LLRs
     on fading are not proven calibrated, and an overconfident reading inflates every score gap.
   - Measure another station's signatures (wrong hash) read against ours: 10,000 decodes per
     channel (AWGN, Good, Moderate, Poor), spread over -10 to +20 dB.
   - Also measure noise alone through the bounded detector: 24 hours of noise per channel class,
     counting accepted signatures.
   - **Passes if** the one-sided 95 % upper bound of the accepted fraction is at most 2e-3 on
     every channel (at 10,000 decodes: 12 or fewer accepted), and noise alone accepts none.
   - **A fail stops the study:** the fix is calibration (phy) or a larger threshold, never a
     looser bound.
2. **Is the signature never the exchange's weakest frame?**
   - Detection probability of the call and answer signatures with their hash known, and the
     frame error rate of frames 3/4 at 224 and 336 air bits, on the same channel points.
   - Grid: AWGN -14 to 0 dB, Good, Moderate and Poor -10 to +10 dB in 2 dB steps; 200 frames per
     point.
   - **Passes if** at each channel's 90 % point of frame 3 at 336 bits, the signature detects at
     least as often.
3. **Does the code pick hold?**
   - From the connect runs of question 4: every short exchange's answer reading, the code it
     named, and whether frame 3 decoded at it.
   - **Passes if**, on every channel, frame 3 decodes at least 95 % of the time when the answer
     names 224 bits.
   - If not, `kShortCodeGap` is refitted on these pairs (the smallest gap that meets 95 % on
     every channel) and question 4 is re-run on fresh seeds.
4. **Does the short call connect sooner, and never less often?**
   - A paired `connect_sweep` A/B on whole seeds: `short_attempts` 1 against 0. 20 seeds per
     cell:
     - AWGN at -12, -6, 0 and 10 dB;
     - Good at -8, 0 and 10;
     - Moderate at 0 and 10;
     - Poor at 10;
     - one VOX cell (500 ms) and one dial/clock cell (7.3 Hz, 100 ppm) at AWGN 0 and Good 0.
   - **Passes if** no cell has a seed that connects under 0 and fails under 1 within the timeout,
     and the pooled median connect time improves where the short exchange succeeds.
   - The fallback's cost is reported per cell: time to Connected when the short attempt fails,
     against the full arm.
   - Each cell's paired difference in connect time is reported with its bootstrap 95 % interval
     (whole seeds resampled).
5. **Is the first burst at the named rung covered?**
   - Paired `transfer_sweep` runs, 4 KB, the cells of question 4: the first data burst's outcome
     at the rung the answer named, against `kMarginZ`'s intended one-sided miss rate.
   - The bits a frame's bit information is read from are correlated, so the margin is proposed,
     not a bound (rate.md).
   - **Passes if** the first burst decodes at least 90 % of the time on every channel.
   - If not, `kMarginZ` is refitted on these runs and question 5 re-run on fresh seeds.
   - Delivered goodput over the whole call (connect included) is reported against the full arm,
     with its bootstrap interval.
6. **Does the bounded detector fit the Pi?**
   - `sync_cost` with and without the bound on the Pi 5 (wide geometry), real-time factor per
     pushed second.
   - **Passes if** the receive path stays within the Pi's budget (pi_timing).

## Tools needed first (Mac, before any data)

- `robust_fer --control call-signature|answer-signature`: the hash pinned as a station pins it.
  With `--foreign`, another station's signature is read against ours (question 1).
- `robust_fer --control short3|short4 --code 224|336`: frames 3/4.
- `connect_sweep` and `transfer_sweep --short-attempts N`.
  - Each short exchange's answer reading, named code and frame 3 outcome go to stderr as one line
    per call (questions 3 and 5).
- `sync_cost --report-lag-bound`.
- Each with a self-test. Nothing runs before the join (`v2-short-call-engine`) is on v2.

## Seeds

75801-77800, registered here:
- 75801-76100: question 1 (foreign signatures; noise runs use 76001-76100 as their noise seeds).
- 76101-76500: question 2.
- 76501-77300: questions 3-4.
- 77301-77700: question 5.
- 77701-77800: refits, used only if a pass rule sends us there.

A re-run after a refit takes seeds from 77701-77800, never a block already used.

## Where it runs

The robust_fer and connect grids run on the builder (Linux Release), not the Mac laptop. The Pi
run is question 6 only. Raw outcomes stay off GitHub. Each question's table, its command lines
and the commit it ran at go to this folder on the study's PR.

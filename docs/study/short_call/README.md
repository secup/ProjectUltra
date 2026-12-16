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
  - Each decodes only against the awaited station's hash. Its false-acceptance bound, 1e-4 per
    decode (fec.md), holds only for calibrated soft bits and only for signatures.
- **The bounded detector:** a station with short calls on reports a chirp within
  `session::maxReportLag`, at 2.2 times the matched filters' work.

## Questions, in order (each gates the next)

1. **Does a station taking calls stay within one uninvited key-down a day?**
   - **The unit is the operator's.** A false call keys the callee's transmitter. The target is at
     most one a day beside a busy QSO: one chirp every 10 s, 360 an hour, each read as a
     signature while calls are taken. That is 1.2e-4 a decode, the design value 1e-4 (fec.md).
   - **Four foreign populations,** each read against our expectation with its KnownBlock armed:
     - other stations' signatures (wrong hash), both kinds;
     - the other role's words: answers read against a call expectation, calls against an answer
       expectation (the coset, on real soft bits);
     - other pairs' spread control frames (Connect, its answer, Disconnect, Ident);
     - other pairs' data-burst members at rungs 1-3 (spread and DQPSK).
   - **The sample size certifies the target.** 30,000 decodes per population, pooled over AWGN,
     Good, Moderate and Poor (7,500 each, -10 to +20 dB). None accepted bounds the rate at
     1.0e-4 a decode (one-sided 95 %: 3 / 30,000), so at 360 chirps an hour about one a day.
     Each channel's count is reported. Any accept is a finding: its seed, its soft bits'
     calibration and its margin are investigated before anything else.
   - **Noise alone**, through the bounded detector, 24 hours per channel class. None accepted
     bounds it only at 3 / 24 = 0.125 an hour, and that is all the run proves. By construction
     the rate is the false chirps' (1 an hour, rx's kFalseSweepsPerHour) times the decode's 1e-4.
   - **Passes if** no population accepts any frame, and noise accepts none.
   - **A fail stops the study:** the fix is calibration (phy) or the threshold derived again,
     never a looser target.
2. **Is the signature never the exchange's weakest frame?**
   - Detection probability of the call and answer signatures with their hash known, and the
     frame error rate of frames 3/4 at 224 and 336 air bits, on the same channel points.
   - Grid: AWGN -14 to 0 dB, Good, Moderate and Poor -10 to +10 dB in 2 dB steps; 200 frames per
     point.
   - A frame f of a point runs on seed + f for every frame type, so the signature and frame 3 see
     the same noise and fading draw. The comparison is paired.
   - **Passes if**, at each channel's 90 % point of frame 3 at 336 bits, the signature is not
     worse. b counts draws where frame 3 decodes and the signature misses, c the reverse. It
     fails if the one-sided exact binomial test on b of b + c (p = 0.5) rejects at 5 %. The
     difference in rates is reported with its 95 % interval.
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
     - one VOX cell (500 ms) and one dial/clock cell (7.3 Hz, 100 ppm) at AWGN 0 and Good 0;
     - two three-station cells (AWGN 0, Good 0): C calls D on the same air while A calls B, so
       each callee hears the other call's signatures and answers. Only these cells exercise the
       crossed-call and foreign-answer protections.
   - The timeout is 300 s per call (connect_sweep's), the pass rule's denominator.
   - **Passes if** no cell has a seed that connects under 0 and fails under 1 within the timeout,
     and the pooled median connect time improves where the short exchange succeeds.
   - The fallback's cost is reported per cell: time to Connected when the short attempt fails,
     against the full arm. So is how often the caller re-keys its Ident (a lost Ident costs a
     turn).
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
  `--foreign signature|role|control|data` reads each question 1 population against our
  expectation.
- `robust_fer --control short3|short4 --code 224|336`: frames 3/4.
- `connect_sweep` and `transfer_sweep --short-attempts N`, and `connect_sweep --pairs 2` (two
  calls on one air) for the three-station cells.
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

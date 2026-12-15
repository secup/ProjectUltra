# Short call: a two-hypothesis rule (plan 2, predeclared; approved by Mac with the leakage amendment)

Plan 1's result (RESULTS.md): no rule was admissible. Its veto compared a real rival with noise's
level, so a weak true sender just under Z_c read as "no rival". This plan decides between the
callee and the strongest rival address directly (Mac), with a third outcome: undecided, where the
callee stays silent and the caller falls back to the full CONNECT. Nothing from plan 1's seeds
sets anything here; the rule's one free number is the false-acceptance target, fixed below.

## The rule (`glrt`)

Notation as PLAN.md: E_t(f) a segment's energy on tone f over the noise's mean bin energy (lead or
known branch), Z(w) = sum over the 13 segments of E_t(w_t). w0 is the callee's best word: the best of
its 16 (one per deaf-after class) over the three CFO bins.

1. **Present:** Z(w0) >= Z, noise's level, as plan 1 (it gates whether anything is there).
2. **Margins.** For a rival w at Hamming distance k from the selected w0, D(w0, w) = Z(w0) - Z(w)
   at the same timing and CFO hypothesis sums only the k segments where they differ: the shared ones
   cancel there, whatever the fade did to them (Codex: they cancel only at the same hypothesis).
   Each rival is scored at its own best CFO bin (the maximum over the same three bins as w0, Mac),
   which only lowers D under "the rival sent it"; D at w0's bin is journalled too. Distances are
   from the selected w0, and each class is filtered by distance as it is enumerated, before its
   maximum is taken. The callee accepts only if both classes clear their margins:
   - near: the strongest of the 25,740 words at distance 7 from w0 (all of them, enumerated; an MDS
     code has C(13, 7) x 15 at that distance): D > delta_7;
   - far: the strongest word at distance 8 or more from w0 among the decoder's candidates and the
     callee's own 15 other words (each at distance 13 from w0): D > delta_13.
3. **Undecided** otherwise: no answer; the caller's full CONNECT follows (session.md, The exchange).
   Rejection of a call that is plainly someone else's is the same silence.

**The margin's law.** Under "rival w_s sent it", the signal on the k differing segments sits on w_s's
tones; w0's tones there hold noise plus leakage of w_s's energy, a fraction eps of it. With eps = 0
the least favourable case is noise alone: D = (G1 - G2) / (Gn / n), G1 and G2 ~ Gamma(k, 1)
independent, Gn ~ Gamma(n, 1) the lead's n = 464 noise bins (n infinite for the known floor).
delta_k solves P(D > delta_k) = alpha / 48 (16 deaf classes x 3 CFO bins: w0 is chosen among 48; the
union bound needs no independence across bins). `margin.py` computes it; at k = 7 its law gives
0.01876 at delta 8 against 0.01864 simulated (2e6 draws).

| alpha | branch | delta_7 | delta_13 |
| --- | --- | ---: | ---: |
| 1e-4 | lead | 21.565239 | 27.253776 |
| 1e-4 | known | 21.193541 | 26.746727 |

The source pins these, rounded up at the sixth decimal (exact: 21.5652386730, 27.2537758927,
21.1935402399, 26.7467265564), with margin.py's check.

**Leakage (Mac's amendment; Codex showed it is not harmless in general).** Leakage onto w0's tone
raises D's tail once it is large enough: with eps = 0.5 at k = 7 the tail is many times the design
level. The margins' law is therefore claimed only for eps <= 0.1, and only under its model.
- The ideal fixed pair (Codex's certificate): independent complex Gaussian bins, fixed signal
  powers, an ideal independent lead estimate or an exact known scale. For eps <= 0.1 the tail's
  supremum over every signal strength S >= 0 is its noise-alone value, for the lead (n = 464) and
  known branches, k = 7 to 13, at the pinned margins and at 0.8x and 1.2x them. The proof
  conditions on the combined Poisson count m of the two noncentral powers (the leak count given m
  is Bin(m, p), p <= 1/11), checks m < 128 in exact rational arithmetic and bounds m >= 128 by
  Chernoff. Only the nominal margins claim alpha / 48.
- `leak.py` reproduces a grid of it: the known floor, nominal and 0.8x / 1.2x margins, S on a log
  grid 1e-3 to 1e6, eps 3.6e-3 to 0.5. Up to eps 0.1 the grid's largest ratio to noise alone is
  0.9992; at 0.2 it is 0.9986 to 1.77 by margin, at 0.5 5.7 to 550.
- The geometry, a model, not a bound on the channel. The three bins are whole-word hypotheses 4.8
  Hz apart; w0's tone and a rival's are at least 140.625 Hz (9 FFT bins) apart. The selected bin
  need not be the nearest, so a tone may be 7.2 Hz off it: a sidelobe of amplitude 0.037 into the
  nearest other tone (energy 1.4e-3). A segment's window takes in the neighbouring segment's tone
  over the multipath delay (2 ms on ITU Poor, 96 samples) plus the sync's timing error. The near
  runs use genie sync (error 0 by construction; the journal records it); with real sync the
  study's association accepts up to 2400 samples, so no timing bound is claimed there. At genie
  timing the spill's amplitude is at most 96 / 3072 = 0.031; added in amplitude to the sidelobe,
  0.068, an energy fraction 4.7e-3 for a fixed pair.
- Under fading that is not a fixed fraction: two-ray cancellation can lower the true tone in a
  segment while the spill from its neighbour stays up, so a realised ratio can exceed the model's.
  The bound is conditional, and the journal measures it: per trial, on the segments where w0 and
  the sent word differ, w0's tone energy and the sent word's at w0's bin and at the sent word's
  best bin, their ratio, both bins and the signed timing error. The results report each cell's
  maximum ratio next to 0.1 (Mac); it includes noise and selection, so it means something only in
  the loud cells (>= 10 dB), where a maximum at or above 0.1 fails the screen.
- alpha is therefore a design target for the ideal pair with eps <= 0.1; the claim rests on the
  measured screen and confirmation below, not on the law alone.

**Why the bound holds, and where it needs a measurement.**
- A sent rival w_s at distance 7 from w0 is in the exhaustive set, so the strongest there has
  Z >= Z(w_s), and accepting needs D(w0, w_s) > delta_7: probability at most alpha / 48 per
  hypothesis.
- A sent rival at distance k >= 8: delta_13 >= delta_k (the margin grows with k), so the same holds
  whenever the far comparator scores at least Z(w_s). When the bounded decoder misses a weak w_s and
  returns a weaker word, it does not. That is measured, not assumed: the study knows w_s,
  so each trial records Z(w_s), the class comparator's score, and `uncovered` = the comparator
  below Z(w_s). The false-acceptance bound is then alpha + P(uncovered and accepted).
- The two classes' margins differ, so D against a far word is held to delta_13, the larger. The
  cost is in detection only against far rivals, which under "the callee was called" are noise
  words (the strongest rival there is a distance-7 neighbour sharing six signal tones).

**The target, declared now:** alpha = 1e-4 per call to a neighbour, from the law. The claim the
measurement must support is at most 1e-3 per neighbour call (plan 1's), so the law leaves a
factor of ten for `uncovered`, leakage and the CFO bins' correlation.

**Plan 1's four failures** (illustration only; their seeds set nothing): seeds 56117 and 56114
have D = 45.02 - 55.13 and 47.41 - 54.39 against the rival found, both negative: undecided. Seed
56091 has D = 86.18 - 85.52 = 0.66 against the strongest rival: undecided.

## Runs (screen seeds 58401-58800 from Mac; one seed per trial, 8 threads)

**A deviation, corrected before any outcome was seen.** The first screen (seeds 58001-58400,
binary from b2fea420) implemented the far class as each bin's decoder winner, rescored at the
three bins: a candidate generated at one bin but strongest at another never competed, against
this plan's text (every generated candidate, each at its own best bin), and Codex built energies
where that accepts what the plan's rule leaves undecided. Fixed at 073ba2be. That run was stopped
unfinished, its outputs sealed unopened and never analysed (their SHA256SUMS hash
9c8875ea15d518c8e7335a3121afef0da2b2982540a808e381e26d9c5cdd6a2d), and seeds 58001-58400 are
retired for this study. The screen runs on a fresh range from Mac, 58401-58800. The decision rules
and the margins are unchanged.

As PLAN.md (the `pd`, `null` and `near` sweeps, cells, pairings, stress pair and both noise branches),
with the one rule `glrt` and plan 1's three kept only as journal columns for comparison. One rule
is screened, so there is no selection among arms.

- `near`: wrong acceptances (each one false), undecided, and `uncovered`, per cell; real-sync
  misses (no chirp found) are counted apart from `uncovered`.
- `pd`: accepted with the right address and class (success), undecided after presence (the
  template cleared Z, a margin did not: the fallback rate), absent (nothing cleared Z), wrong
  class (too low: unsafe; too high), per cell.
- `null`: acceptances (expected 0; any one disqualifies the rule), and the presence gate's
  template maximum against its union bound as plan 1 (whole-seed bootstrap, 20,000 draws, seeds in
  order, the sorted draws' element at index floor(q x 20,000)). The decision is joint over both
  branches and the four levels: an excess is a lower limit at 0.05/8 above the level; the 0.05/4
  limits are descriptive. D has no tested law under noise alone: there w0 and both
  comparators are selected maxima; its law is checked by margin.py's simulation and leak.py.
- The journal adds, per trial: w0's class and bin; each class's comparator, its distance, bin and
  Z; both D's at the comparator's best bin and at w0's; eps's empirical counterpart; and, written
  after the decision so nothing feeds it, Z(w_s) and `uncovered` when a call was sent.

## Decision rules (declared now)

- **Screen:** 0 `near` acceptances in every cell (400 trials: the worst cell's risk below 0.746 %
  at 95 % for this one rule), 0 unsafe classes in every `pd` cell, 0 `null` acceptances, no excess
  of the presence gate's template maximum over its union bound (the joint 0.05/8 limit, as above),
  and every loud `near` cell's leakage ratio below 0.1. D under noise alone has no tested law and no
  gate: margin.py, leak.py and the certificate carry it. Then a frozen confirmation on fresh seeds (Mac), 2,995 trials in each
  `near` cell, 0 acceptances, before any claim of 1e-3 a neighbour call (0 / 2,995 bounds it at
  0.09997 %, one-sided 95 %).
- **The fallback rate is the second result,** reported per cell with its 99 % point (the SNR where
  success, i.e. accepted and right, reaches 99 %, as PLAN.md) and the undecided share at each SNR.
  If undecided dominates near the floor, the short call needs more address distance there: a wire
  decision for later, not a rule change.
- **Against plan 1,** on the same trials, descriptively: the success curves of `decode`, `top7` and
  `veto` next to `glrt`'s.
- Results go to session.md's short-call section and to Mac. Nothing in the call path changes.

## Code (tools/call_study, before any seed)

The verdict already computes Z(w0), the audit's distance-7 maximum and the decoder's best word. To
add: the comparator classes by distance from w0 (the callee's own other words included), Z(w_s)
from the trial's truth, the margins from `margin.py`'s table (lead and known, pinned in the source
with the law's check), and the new journal columns. Smoke on throwaway seeds 900001+ only. The confirmation's seeds come from
Mac after the screen passes.

## Amendment: the noise reference per tone (Mac's ruling; the confirmation on 58801 superseded)

**Why.** The rule normalised every tone by one flat mean over the 16 tones. A real receiver's IF
passband shapes the antenna's noise with the signal, so the noise level differs per tone.
- A +-3 dB tilt (+1.5 dB at the top, -1.5 at the bottom) puts per-tone noise at 0.71-1.41 of the
  flat mean.
- For a neighbour whose 7 differing segments put w0's tones high and the rival's low, D under noise
  is about 1.41 G1 - 0.71 G2: mean +4.9, sd about 4.1. P(D > delta_7) is then of order 1e-5,
  against the design's alpha / 48, 2e-6.
- A 2.4 kHz SSB filter's upper skirt does the same non-linearly: behind 300-2700 Hz with a 300 Hz
  transition, the top call tone (2578.1 Hz) sits in the skirt.
- The confirmation on 58801-61795 confirmed the flat rule. It was stopped unfinished on Mac's
  ruling and sealed unopened (its MANIFEST: SUPERSEDED, SHA256SUMS c36a44fd...). Those seeds are
  retired.

**The candidates** (call_study `--reference`; one model for the call and the answer):
- **fitted:** the 16 tone means over the lead fitted as a line in dB against frequency
  (2 parameters); each tone normalised by the line at its frequency. The law is taken as the 464-bin
  one (an approximation: 2 degrees of freedom spent), with the same margins.
- **local:** each tone's own mean, 29 bins. Z / 13 is not exactly F(26, 58) (each segment's tone is
  normalised by its own tone's estimate), but every tone's estimate has 29 bins, so the margins
  are Codex's law at n = 29: delta_7 28.086488, delta_13 36.108331, presence Z 73.6645 (vs 21.565239,
  27.253776, 44.6815 at 464), pinned and checked at startup like the others.
- **flat:** today's rule, run as a descriptive arm only.

**The screen** (seeds 62201-62600 from Mac, 400 per cell; lead noise; each cell run under each
candidate on the same seeds):
- The receive chains:
  - no filter;
  - 300-2700 Hz at transitions 150 and 300 (sim::IfFilter, no tilt);
  - +-3 and +-6 dB tilts once Mac's sim PR lands (the same cells, on the same seeds, added then).
- The cells: plan 2's pd set and near set (random, worst pair, clustered; AWGN, Good, Moderate,
  Poor) on both sync branches, and null.
- **Decision (declared now):** a candidate is admissible if, in every chain:
  - every near cell has 0 glrt acceptances;
  - the null shows no joint 0.05/8 excess over its union bound.
  Among admissible candidates, the lower mean 90 % point decides: the mean over every genie pd
  cell (5 channels) in every chain, linear between grid points as analyse2's crossing. A
  difference below 0.25 dB is a tie and goes to fitted, the lower-variance estimate (Mac). An
  unresolved 90 % point, or no admissible candidate, goes back to Mac. The null's joint limit is
  0.05/8 per chain, as plan 2's. `reference.py` applies this, committed before any table is read.
- The fitted reference must also cost nothing measurable on the unfiltered chain (descriptive: its
  90 % point against flat's).
- Then one frozen confirmation of the amended rule on a fresh range from Mac.

### Amendment status: neither candidate's law holds (Codex, verified); the running screen is descriptive

- **local:** the n = 29 shared-scale law is NOT conservative (Codex's exact counterexample,
  reproduced here).
  - A word with one tone c in all its differing segments has a score X with a single denominator,
    while a rival on other tones is independent of it. Nothing cancels, unlike a shared scale.
  - P(X - Y > d) >= S_X(d + 29k/28) gives 4.88e-6 at k = 7 and 1.14e-5 at k = 13, against
    alpha / 48 = 2.08e-6.
  - The two-constant case at k = 13 integrates to 2.19e-5 (Codex); Monte Carlo here gives 2.35e-5
    (4e6 draws), against 1.75e-6 for the shared law it was meant to match.
- **fitted:** no law. The line in log-power is biased low ((10/ln 10)(psi(n) - ln n) per tone
  mean), and its weights are partly negative. The answer's top tone lies beyond the last reference
  tone. Its tails depend on the word's tone sequence (Codex, 124326).
- **So** part A on 62201-62600 cannot certify either candidate. It runs to the end as a
  descriptive record: how flat, fitted and local behave behind the skirts. Nothing is tuned on
  it, and its seeds are spent. The decision screen waits for a derived law per candidate, then
  needs fresh seeds from Mac.

### Mac's ruling: local, with the certified law (Codex 125450)

- Fitted is retired: it has no law. Codex's Mellin quadrature, on flat iid noise, puts its presence
  at 13.4x and its delta_13 at 6.9x their budgets for constant edge-tone words. Flat plus a guard is
  retired too: it would be silent on common radios.
- **Local's law**, from Codex in exact rationals (local_exact.py). It is an upper envelope over
  every repeated or cross-shared tone pattern, at a fixed bin, in iid noise, with each tone's scale
  an independent Gamma(29)/29:
  - presence Z 73.664520;
  - delta_7 31.691005;
  - delta for distances 8 to 13: 44.362398.
  Each six-place pin fails one unit lower. Constant words attain the presence and k = 13 envelopes.
  At k = 7, two constant lists cannot come from a valid distance-7 pair, so that envelope is
  conservative there.
- **Not covered yet:** leakage (plan 2's certificate covered the scalar reference), fading, and
  the n = 87 widening (Mac's refinement, still to be priced).
- **Next:** rescore.py prices these levels on part A's journals, descriptively. Then the tool takes
  the pins, and the decision screen runs on fresh seeds.

### The production pins and n = 87 (Mac, after Codex 125921)

- **Tight code-pattern pins at n = 29** (Codex, proof.py): Z 73.664520, delta_7 31.596042,
  delta_8..13 44.362398.
  - They cover the RS code's attainable patterns, cross-side shared tones included. At k = 7 the
    worst is a constant w0 against a rival of tone multiplicities (4, 2, 1), attained in 4 of the
    1716 root sets.
  - **They become the production pins once leakage is certified for them.** Until then, part A's
    rescore keeps the declared conservative 31.691005.
- **n = 87** (each tone's bin +-1 in the lead), ideal matched noise: Z 51.659561, delta_7 24.183158,
  delta_8..13 31.796486.
  - Open: the skirt bias (3 discrete bins under a 0.2 dB/Hz slope read 0.72 dB high at the centre)
    and the correlation after the analytic filter and the IF skirt, bounded together, with leakage.
- **Decision (Mac, declared now):** if n = 87's leakage- and skirt-inclusive margins beat n = 29's on
  the rescored pd by at least 0.5 dB at the 90 % point (reference.py's mean over the genie pd cells),
  n = 87 goes into the tool; otherwise n = 29.

### Mac's rulings after Codex's filter round (130351-131909)

1. **Production pins (local, n = 29):** Z 73.664520, delta_7 31.596042, delta_8..13 44.362398.
   Codex's tight proof passes leakage at eps <= 0.1, nominal and 0.8x / 1.2x (tight.py; worst
   stress ratio to the envelope 0.9996). **Open:** filtered noise. The proofs assume ideal fixed-bin
   iid noise. Through the real filters, bins are correlated and their means unequal; Codex's joint
   envelope will cover that.
2. **The reference is measured at each trial CFO bin.** This is part of the rule: the lead's
   reference sits on the same frequency grid as each hypothesis it normalises.
   - The tool measured it once at the chirp's CFO and reused it across the +-4.8 Hz bins.
   - Through the real filter chains over a +-100 Hz dial, that reuse biases a 3-bin reference
     0.92-1.10. Matched at each bin, the bias is 0.991-1.006 (Codex 130500).
   - Fixed in call_study (one lead measurement per trial bin).
3. **Part A was stopped and sealed as descriptive:** fitted 77 of 105 runs, local and flat never
   started (MANIFEST, SHA256SUMS 808f8b49...). Its reference was the reused centre one, and its
   journals hold no +-1 bins, so it can price neither the shipped rule nor n = 87.
4. **Order:**
   - (a) the tool: a matched lead per bin, with local87 as a reference option (done);
   - (b) Codex's joint correlated envelope for n = 87;
   - (c) the >= 0.5 dB rule applied to a modelled pd shift from the pins, as MEMO_DISTANCE did for
     codes. If marginal, n = 29;
   - (d) the decision screen with the chosen reference on fresh seeds 63001-63400;
   - (e) the confirmation range from Mac after it passes.

### Codex's filtered bounds and Mac's rulings (132323-133036)

The levels below are Codex's sufficient levels, Z / delta_7 / delta_8..13, not minima. Its model:
- the actual analytic and IF taps;
- both 300-2700 IFs (transitions 150 and 300 Hz) and no IF;
- finite windows, correlated numerators, unequal and correlated 87-bin estimates;
- leakage <= 0.1 in true per-bin noise units.

| Range | n = 29 matched | n = 87 matched |
| --- | --- | --- |
| full dial +-100, search to +-105 | **86.6 / 39.6 / 57.9** | **61.5 / 30.5 / 42.1** |
| corrections within +-55 | 78.3 / 35.1 / 49.8 | 54.7 / 26.6 / 35.5 |
| 7.3 Hz +- the three bins | 77.0 / 34.1 / 48.3 | 53.3 / 25.6 / 33.9 |

- The reused-centre reference at n = 87 would need 67.4 / 34.5 / 47.9. Across both transitions its
  bias is 0.8847-1.1266; matched (search edge +-105), 0.9700-1.0100.

Mac's rulings:
1. One common rule over the full dial (+-100, search to +-105): a station does not know its dial
   error in advance. The +-55 and 7.3 Hz rows are sensitivity only.
2. **The production pins are the filtered, full-dial, leakage-inclusive levels** (the bold row),
   never the ideal ones. This supersedes 73.664520 / 31.596042 / 44.362398 above.
   - Step (c) compares like for like: n = 29 at 86.6 / 39.6 / 57.9 against n = 87 at
     61.5 / 30.5 / 42.1, on a modelled pd shift. >= 0.5 dB -> n = 87, otherwise n = 29.
   - Any replay of n = 29's journalled Z and D is labelled a pricing proxy: an 87-bin reception
     changes the scores themselves.
3. Presence uses the filtered law's Z, in the tool (`--pins`) and in production, not the ideal F.
4. Tilt cells are a check, not a claim, until Codex extends the bound to +-6 dB (+-12 headroom) or
   shows the skirt case dominates it.
5. The receive chain settles before the lead (caf0d09e: kSettle 6144, kLead 97344, settleSamples
   refuses a longer chain). Part A and plan 2 ran no IF and are unaffected.
6. The decision screen runs on 63001-63400 with the chosen pins.

### Step (c): the modelled pd shift (pd_shift.py)

`python pd_shift.py 4000 SEED` (the default grid, -15 to -9 dB in 0.25 dB steps; each point's
accepted counts printed). distance_model.py's idealised glrt (AWGN, genie timing and CFO, (13, 7)), each tone normalised by a
local reference of `bins` noise bins shared by every segment using the tone, a random sent word,
both references on the same draws, each at its filtered full-dial pins. 4000 trials a point,
0.25 dB grid, two seeds:

| seed | pd 50 %: n = 29 / n = 87 / shift | pd 90 %: n = 29 / n = 87 / shift |
| --- | --- | --- |
| 1 | -12.323 / -13.313 / 0.991 dB | -11.538 / -12.493 / 0.955 dB |
| 2 | -12.307 / -13.316 / 1.009 dB | -11.512 / -12.504 / 0.992 dB |

(The two seeds first ran concurrently and printed in completion order, which swapped their labels
here; seed 1's rerun at e09836b9 reproduces its row exactly, so the rows above are relabelled.)

The modelled shift at the 90 % point is about 1.0 dB, over the 0.5 dB rule: **n = 87 by the rule**
(Mac rules). A model: the filters' correlation enters only through the pins; the screen measures.

### Mac's ruling: n = 87; the decision screen (63001-63400)

- **n = 87.** The modelled shift (about 1.0 dB at both pd points, both seeds) clears the 0.5 dB
  rule. The shift is modelled: the filters enter it only through the pins. The screen is the
  measurement.
- **The rule screened:** glrt with the local87 reference (each tone's bin and its +-1 neighbours,
  87 bins from the 2 s lead), measured at each trial CFO bin, at the filtered full-dial pins
  `--pins 61.5:30.5:42.1` (presence at the filtered Z, not the ideal F).
- **The runs (RUNS.txt, 113, 400 trials each, seeds 63001-63400):**
  - part A's 105 cells: chains none, 300-2700/150, 300-2700/300; pd (AWGN, Good, Moderate, Poor,
    Good worst) and near (random, clustered, worst pair; four channels) on both sync branches, and
    null (60 s);
  - 8 **check** cells behind 300-2700/150 tilted +6 and -6 dB: pd Good real, near AWGN random and
    worst pair real, null. Checks, not claims, until Codex extends the bound to the tilts.
  - Tool caf0d09e (the chain settles before the lead); exe sha256 in MANIFEST.
- **Decision (declared before any table is read):**
  - 0 glrt acceptances in every near cell of every chain (the worst cell's risk below 0.746 % at
    95 %);
  - 0 unsafe classes in every pd cell;
  - 0 null acceptances;
  - every loud near cell's leakage ratio below 0.1.
  - The presence maximum against a union bound is **descriptive**: with correlated filtered bins
    no scalar law gives it. Codex's sufficient levels carry the false-alarm budget.
  - Second result: each pd cell's 90 % and 99 % points and the undecided share per SNR.
  - A tilt check that fails any of the above goes back to Mac before any claim.
  - Pass -> one frozen confirmation on a fresh range from Mac, 2,995 trials in each near cell.

### Before any screen table is read: decision.py's input checks; Mac's tilt rulings

- **decision.py tightened (Codex 140557, its patch applied as sent, test_decision.py beside it:
  113 synthetic tables unchanged, 18 mutations refused).** Validity only; the thresholds and
  interpolation are unchanged:
  - a null seed must hold 72 windows (60 s), and its summary line must equal the seeds' sums;
  - the four rule rows of an SNR must share their tallies (miss, detect, search and audit
    counts, mean, uncovered, eps_max), and p_success must be success / 400;
  - a loud near cell must carry a measured eps_max (the -1 sentinel there is malformed);
  - a genie pd cell must miss no chirp.
- **The two tilt null checks run at caf0d09e are invalid:** with the IF tilted the chain remembers
  2418-2420 samples, past that tool's 2112 between the lead and the null's first candidate, so
  the first candidate shared antenna noise with the reference (Codex 133507). They are rerun on
  e09836b9 (the 3000 guard) on the same seeds, and only the reruns are read.
- **Tilt scope, extended by Mac before the decision is read:** production holds over tilts 0, +-3
  and +-6 dB, so **the production pins are 61.8 / 30.7 / 42.3** (n = 87, Codex 134023; +-12 is
  headroom, not claimed).
  - The screen runs at 61.5 / 30.5 / 42.1. Its safety result carries over: higher margins can
    only remove acceptances.
  - Its pd is re-scored exactly from the journals at the production pins (the same reference and
    scores: a replay, not a proxy).
  - The confirmation runs at 61.8 / 30.7 / 42.3 directly.
  - The claim says "at" the discrete tilts 0, +-3, +-6 until Codex shows the levels monotone or
    smooth in tilt between them ("up to +-6 dB" then).

## The decision screen's result and the confirmation

- **The screen PASSES** (decision.py on the 111 valid tables and the 2 tilt null reruns): 0 glrt
  acceptances in every near cell and null, 0 unsafe classes, every loud cell's leakage under 0.1,
  on all three chains and both tilt checks. pd 90 % points -5.2 to -5.9 dB on the fading
  channels; AWGN, goodworst and every 99 % point unresolved on the screen's grids. The replay at
  the production pins (rescore.py, every row first reproducing its own decision): 0 near, 0 null,
  0 unsafe; pd loses at most 5 of 400 at a point. Sealed with the run.
- **The confirmation (Mac's ruling)**, at 61.8 / 30.7 / 42.3, local87, on e09836b9's binary for
  every cell (one exe, the null guard in):
  - chains none, 150 Hz, 300 Hz, and the 150 Hz IF tilted +-6 and +-3 dB, each the full cell set:
    24 near cells, 10 pd cells and a null (245 tables; no carve-out per tilt);
  - near: 2,995 trials a cell on seeds 64201-67195, the screen's grid. Decision: 0 acceptances in
    every cell, then "<= 1e-3 per neighbour call at 95 %" (0 / 2,995 -> 0.09997 %), at the IF tilts
    0, +-3, +-6 dB;
  - pd: 400 a point on 67201-67600, grids extended to resolve the open points (AWGN -13..-7,
    fading -4..+6, 1 dB steps, plus the 10 and 25 dB controls): 90 % and 99 % points and the
    undecided share; 0 unsafe classes required;
  - null: 28,800 windows a chain on 67201-67600: 0 acceptances, exceedances descriptive;
  - the reader is confirm3.py, frozen before any table exists (test_confirm3.py: a planned
    245-table directory passes, and 11 mutations each fail or are refused);
  - run order: the untilted chains, then +-6, then +-3, at below-normal priority (gates first).
- **Amendment to the frozen reader, before the first read** (Codex 151427 and 151855, Mac agreed):
  confirm3.py frozen at b17e430f still printed PASS on some corrupted synthetic tables: a near row
  with every chirp missed but a measured leakage or mean, a present near row with no leakage, any
  tap count, header lines appended after the header, per-rule inconsistencies (top7 or decode
  undecided, veto ties over detect), detections with a zero mean, "2_995" as a count; and a true
  FAIL exited 0, a malformed late table after partial PASS lines. Codex's validation-only patch
  pins every header line exactly (the designated binary's taps, the clustered address's line,
  the column lines), reads counts as strict decimals, checks rule and heard / leakage consistency
  and the mean against the detections, prints nothing before the verdict and exits 0 / 1 / 2 for
  PASS / FAIL / malformed. A fading 90 % point already above target at -4 dB is reported
  left-censored ("< -4"), never interpolated or filled from the controls. No threshold, grid or
  decision changed. Checked before commit: the patched reader with only the screen's constants
  swapped in accepts all 113 real screen tables (so it refuses nothing the tool really writes);
  test_confirm3.py passes 245 tables and 25 mutations under -I -B and -O. No confirmation table
  was read before it.

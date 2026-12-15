# Short call: detection study plan (predeclared, before any reserved seed)

Scratch study for session.md's "A short call (design for measurement, not built)", step 1 of its
measurement plan: does the callee find its own call, and only its own? Code: `tools/call_study/`
(`call_study`, Release). Nothing here touches the call path.

## What is built

- The signature as designed: the dual chirp, then 13 segments of 3072 samples, one 16-FSK tone
  each (468.75 + 140.625 t Hz, continuous phase), the tones a (13, 7) Reed-Solomon codeword over
  GF(16) (x^4 + x + 1, points alpha^0..alpha^12) of the 24-bit hash (6 nibbles) and the caller's
  deaf-after class (1 nibble). Through tx's robust 16-FSK peak control at full peak.
- The air: sim's `Path` (AWGN, ITU Good, Moderate, Poor) and `Receiver`, the gate's SNR (peak over
  the noise in 3 kHz), dial 7.3 Hz, a 2 s idle lead before the chirp from which the callee
  measures its noise's mean bin energy.
- Sync: genie (true start and CFO) or real (sync's `ChirpDetector`). Three CFO bins: 0, +-4.8 Hz.
  The real arm's association is truth-assisted, as in the bottom-rung study (Codex): the detection
  nearest the true chirp within +-2400 samples, no sweep-order check. Its curves are "detected
  sync, assisted association", not a station's acquisition; every missed chirp counts as a miss.
- The noise test: Z, the sum of the 13 segments' energies on a template over the noise's mean bin
  energy. Two noise branches, both recorded (Codex):
  - `--noise lead`: the mean from the 2 s idle lead before the chirp, 464 bins, so under noise
    Z / 13 ~ F(26, 928): threshold 44.6815 at 1e-6 / 48 (16 deaf-after classes x 3 CFO bins,
    union bound). A station measures its floor this way.
  - `--noise known`: from one 300 s record of the receiver's own (75,472 bins), shared by every
    seed, with Gamma(13, 1) as an approximation: 43.2051 (the finite-record ratio law would
    give 43.2140; Gamma's level is about 1.0065e-6). The realised bin mean is printed.
- One verdict per candidate, global over the three CFO bins (Codex): the callee's best template
  (its deaf class, and how many segments its tone tops in its bin), the bounded decoder's best
  word over all bins, and the strongest rival that is none of the callee's 16 words, from the
  bounded search and from an exhaustive audit of every distance-7 neighbour of each of the 16
  (16 x 1716 x 15; whether the audit beat the search is counted). Every rule decides on that one
  verdict, so the three arms are paired trial for trial in one run:
  - `decode`: the decoder's best word is one of the callee's 16 and clears Z.
  - `top7`: the callee's best template clears Z and its tone tops at least 7 of the 13 segments of
    its bin (a neighbour shares at most 6).
  - `veto` (Mac): the callee's best template clears Z and no rival scores above both it and Z_c,
    the noise law's quantile at 0.01 expected noise words over 2^28 words x 3 bins (55.4224
    lead, 53.0234 known; 16.8 noise words are expected above Z, which is what the full decode
    pays for). A rival equal to the callee's best is inconclusive: rejected and counted.
- Success (`pd`) is the callee's address AND the caller's deaf-after class; a class too low (the
  callee would answer into a deaf receiver: unsafe) and too high are counted apart, and the
  search's own loss (the callee's word outscored the decoder's winner) is global.
- Each journal file is unique to one run, and a manifest records its channel, sync, noise, pair,
  clustered flag, SNR list, seed range and binary hash; the analysis checks every planned key is
  present once and that tallies do not depend on thread order. In `null` rows the sent, class and
  chirp columns are placeholders.
- A per-trial journal (`--journal`, a failed open, write or close fails the run) keeps every
  verdict for paired analysis, unrounded (%.17g), with each rule's acceptance, class and tie
  flag, the exact thresholds in its header, and one row per window for `null`. It keeps the
  bounded search's and the audit's maxima apart: the veto with the audit is an augmented rule,
  never evidence for a bounded-only one; `audit_changed` counts the trials where the audit alone
  changed the veto's decision.

## Smoke (throwaway seeds 900001+, 20-40 trials; not results)

The known-noise threshold computes to 43.205 (Codex's figure; the smoke used it). The plain template score accepted 40 of 40
loud calls to a neighbour (Codex's objection, confirmed). `decode` lost about 1.5-2 dB against
the template alone at AWGN (40 trials: 97.5 % at -15 dB, 57.5 % at -17), almost all of it
fundamental (another word outscored the callee's), not the bounded search. `top7` kept the
template's sensitivity (92.5 % at -17) but accepted 1 of 40 loud neighbour calls on Good at
+10 dB. `veto`, added after Mac's derivation and before any reserved seed: 85 % at -17 dB
(40 trials), 0 of 160 loud neighbour calls accepted on Good at -4 to +10 dB. No arm is tuned on
these, and no more smoke runs.

## Runs (seeds 56001-56400, one seed per trial, paired across arms; 8 threads)

1. `--test pd`, both noise branches, genie and real sync (all three rules in each run):
   AWGN -20 to -13 dB in 0.5 dB steps; Good, Moderate and Poor -14 to -4 dB in 1 dB steps;
   Good again on the clustered address (`--worst`: the largest mean phasor at 0.5 ms of 200,000
   addresses); loud intended calls as controls, +10 and +25 dB on every channel. 400 trials a
   point. The journal also keeps the callee's best template's seven weakest segments' sum, an
   erasure diagnostic (Codex): under a different word at distance 7, at least 7 positions are
   noise only; logged, not a rule.
2. `--test null`, both noise branches: 400 seeds x 60 s of noise, 72 non-overlapping candidates
   a seed, counted per seed (a seed's candidates share its noise estimate: not 28,800
   independent trials): exceedances of the callee's 48-template maximum at per-candidate 1e-1 to
   1e-4 against the union bound of its branch's law, of the decoder's winner (a selected
   statistic, no such law), and acceptances by each rule (expected 0).
3. `--test near`, lead noise, genie: a call to a neighbour at distance 7 (six shared tones, its
   leading coefficient a in 1..15), AWGN,
   Good, Moderate, Poor, at -12 to +10 dB in 2 dB steps and +25 dB (the danger window is a
   competitor loud enough to lift the callee's template through the shared tones but not itself
   credible, so the cells span the floor up), 400 trials a cell, reported separately for three
   pairings: a random neighbour; the clustered callee address (`--worst`); and the worst pair
   (`--pair worst`): the stress neighbour (Codex's correction of Mac's coherence criterion): of
   all 1716 six-segment sets x 15 coefficients, the largest |s - u|, s and u the mean phasors
   e^(-j 2 pi f tau) of the six shared and seven unique tones at the profile's ray delay
   (0.5 / 1 / 2 ms; AWGN uses 0.5). At the equal-ray phase that notches against u, the unique
   tones' gain is 1 - |u| and the shared ones' 1 - Re(s conj u) / |u|; both are journalled (gains
   at the notch of u, not necessarily at the phase that realises the largest contrast). (The
   unique tones' coherence alone does not keep the shared ones up: a word of one tone throughout
   is perfectly coherent and its notch takes every tone.) A static stress case, not a worst
   fading probability; ties keep the first in (set, coefficient) order. Vectors (Codex's, reproduced
   independently): own 1234567 gives 841a073 at 0.5 ms (a = 4, shared 3, 5, 7, 8, 9, 10,
   |s - u| 1.54248657, gains 0.19072004 / 1.66960080), 7a49b0b at 1 ms and d110dbb at 2 ms.
   0b75a1c (|s - u| 1.24607310) is only the earlier high-coherence control.
   A near call always differs from the callee in address AND class (the monic difference changes
   the deaf nibble), so every near acceptance is a false acceptance; success and class errors are
   `pd`'s alone. The journal records the callee's and the sent word's hash and class.

## Predictions (computed, session.md)

- AWGN, genie: the template detects 99 % at about -16.7 dB; `decode` needs more (smoke: 1.5-2 dB).
- Good, random addresses (about two branches): 99 % near -8 dB on the template; the clustered
  address (about one branch) well below 99 % at -8, its retry carries it.
- Real sync: the chirp's misses (1.5-2 % on Good at -5 to -4 dB, more near -11) cap every curve.
- Null: the 48-template maximum at or below the union bound at every level.

## Decision rules (declared now)

- Admissibility is a screen, not a reliability pass. An arm passes it only with 0 `near`
  acceptances in every cell, the stress pair's included. For one fixed rule that bounds the
  worst cell's risk at 0.746 % (95 %); choosing among three rules on the same trials raises it to
  1.018 % (Codex). The chosen arm is then frozen and run on fresh trials (seeds from Mac) at 4093
  a cell, 0 acceptances allowed, before any claim of 0.1 % a neighbour call and before any A/B.
- Of the admissible arms, the one with the lower 99 % success point (address and deaf class,
  lead noise) at AWGN and at Good (genie) goes into
  the design note; if neither is admissible, the note says the neighbour test is open, with the
  numbers, and nothing is tuned on these seeds.
- The 99 % point is where the failure rate, falling as SNR rises, crosses 1 % (equivalently
  success rising through 99 %), on each sweep's full contiguous grid as specified above (AWGN:
  17 points, -20 to -13 dB in 0.5 dB steps; each fading sweep: 11 points, -14 to -4 dB in 1 dB
  steps), the +10 / +25 dB loud controls excluded. Exactly 396/400 counts as reaching it. It is interpolated linearly between the
  last grid point below and the first at or above; a plateau at 99 % takes its first point. A
  curve with no crossing in the grid, or with more than one, stays unresolved and is reported as
  such, never extrapolated. Arms tied, or split between AWGN and Good, stay undecided. The
  primary curves are random addresses, lead noise, genie sync.
- `null`: the 48-template maximum's exceedances are compared with the union bound of the branch's
  law with whole-seed bootstrap intervals (not a binomial over candidates), the four levels
  judged together within each noise branch (Bonferroni over 4, as they share each seed's noise
  estimate), and over all eight if either branch's rejection would bear on a shared claim; an excess beyond the
  interval at any level means the noise law is wrong, reported before anything else. Any
  acceptance under noise disqualifies its rule.
- An arm is admissible only if it accepts no deaf-after class below the one sent (unsafe) in any
  `pd` cell, as for neighbours; classes too high are reported.
- Results go to session.md's short-call section and to the owner; nothing changes in the call
  path from this study.

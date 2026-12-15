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
- The noise test: Z, the sum of the 13 segments' normalised energies on a template; threshold
  43.205 = the Gamma(13, 1) quantile at 1e-6 / 48 (16 deaf-after classes x 3 bins, union bound).
- Two neighbour tests, the arms:
  - `decode`: a bounded ordered-statistics decode (the 7 most reliable segments, every single
    substitution, pairs among the next three tones: 295 words) must return one of the callee's
    16 words, which clears the threshold.
  - `top7`: the callee's best template clears the threshold and its tone is the strongest of 16
    in at least 7 of the 13 segments (a neighbour shares at most 6).
  - `veto` (Mac): the callee's best template clears the threshold and no other word scores above
    both it and Z_c = 53.0, the Gamma(13, 1) quantile at 0.01 expected noise-only words over
    2^28 words x 3 bins (16.8 are expected above 43.2, which is what the full decode pays for).
    The competitor is the bounded search's best word that is none of the callee's 16. Only a
    credible competitor vetoes: a likelihood-ratio test with a stated threshold, where `top7`
    counts tones with no fading model.

## Smoke (throwaway seeds 900001+, 20-40 trials; not results)

The threshold computes to 43.205 (Codex's figure). The plain template score accepted 40 of 40
loud calls to a neighbour (Codex's objection, confirmed). `decode` lost about 1.5-2 dB against
the template alone at AWGN (40 trials: 97.5 % at -15 dB, 57.5 % at -17), almost all of it
fundamental (another word outscored the callee's), not the bounded search. `top7` kept the
template's sensitivity (92.5 % at -17) but accepted 1 of 40 loud neighbour calls on Good at
+10 dB. `veto`, added after Mac's derivation and before any reserved seed: 85 % at -17 dB
(40 trials), 0 of 160 loud neighbour calls accepted on Good at -4 to +10 dB. No arm is tuned on
these, and no more smoke runs.

## Runs (seeds 56001-56400, one seed per trial, paired across arms; 8 threads)

1. `--test pd`, all three rules, genie and real sync:
   AWGN -20 to -13 dB in 0.5 dB steps; Good, Moderate and Poor -14 to -4 dB in 1 dB steps;
   Good again on the clustered address (`--worst`: the largest mean phasor at 0.5 ms of 200,000
   addresses). 400 trials a point.
2. `--test null`, all three rules: 400 seeds x 60 s of noise, every non-overlapping candidate
   (about 28,800): exceedance rates of the callee's 48-template maximum at per-candidate 1e-1 to
   1e-4 against the union bound, and of the decoder's winner (a selected statistic, no chi-square
   law); acceptances (expected 0).
3. `--test near`, all three rules, genie: a call to a neighbour sharing six random tones, AWGN,
   Good, Moderate, Poor, at -12 to +10 dB in 2 dB steps and +25 dB (the danger window is a
   competitor loud enough to lift the callee's template through the shared tones but not itself
   credible, so the cells span the floor up), 400 trials a cell, reported separately for three
   pairings: a random neighbour; the clustered callee address (`--worst`); and the worst pair
   (`--pair worst`, Mac): of all 1716 six-segment sets, the neighbour whose 7 unique tones have
   the most coherent mean phasor at the profile's ray delay (0.5 / 1 / 2 ms; AWGN uses 0.5), so
   on two equal rays its unique tones fade together while the shared ones stay up: the binding
   case for every arm.

## Predictions (computed, session.md)

- AWGN, genie: the template detects 99 % at about -16.7 dB; `decode` needs more (smoke: 1.5-2 dB).
- Good, random addresses (about two branches): 99 % near -8 dB on the template; the clustered
  address (about one branch) well below 99 % at -8, its retry carries it.
- Real sync: the chirp's misses (1.5-2 % on Good at -5 to -4 dB, more near -11) cap every curve.
- Null: the 48-template maximum at or below the union bound at every level.

## Decision rules (declared now)

- An arm is admissible only if `near` counts 0 acceptances in every cell, the worst pair's
  included (400 trials: a 95 % upper
  bound of 0.75 % per loud neighbour call; a claim of 1e-3 needs about 3000 trials a cell, run
  only for the admissible arm before any A/B).
- Of the admissible arms, the one with the lower 99 % point at AWGN and at Good (genie) goes into
  the design note; if neither is admissible, the note says the neighbour test is open, with the
  numbers, and nothing is tuned on these seeds.
- `null`: if the 48-template maximum exceeds the union bound by more than its binomial 95 %
  interval at any level, the noise test's law is wrong and is reported before anything else.
- Results go to session.md's short-call section and to the owner; nothing changes in the call
  path from this study.

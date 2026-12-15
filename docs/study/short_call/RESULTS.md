# Short call: detection study results (seeds 56001-56400)

Run per PLAN.md at d0de3e19, unchanged (one erratum: its AWGN sweep is the 15 points from -20 to
-13 dB in 0.5 dB steps, plus the two loud controls, as run; "17" counted the controls), on Windows: MSVC Release (/O2 /DNDEBUG), `call_study`
rebuilt clean at that commit, sha256 5ed5c01fbd0f7204..., 8 threads a run, 34 runs (20 `pd`, 2 `null`,
12 `near`), 400 trials a point. Every run finished; no stderr. The analysis is
`analyse.py` here, which applies PLAN.md's decision rules as declared; the journals stay local.

## Verdict: no arm is admissible; the neighbour test is open

The screen allows 0 `near` acceptances in every cell. Acceptances of a call to a neighbour at
distance 7 (every one false), over -12 to +25 dB:

| channel | pairing | decode | top7 | veto |
| --- | --- | ---: | ---: | ---: |
| AWGN | random / clustered / worst pair | 0 / 0 / 0 | 4 / 6 / 4 (all at -12) | 0 / 0 / 0 |
| Good | random / clustered / worst pair | 0 / 0 / 0 | 31 / 51 / 64 (-12 to +10) | 0 / 0 / 0 |
| Moderate | random / clustered / worst pair | 0 / 0 / **1** (-12) | 51 / 41 / 54 | 0 / **1** / **1** (-12) |
| Poor | random / clustered / worst pair | 0 / 0 / 0 | 67 / 48 / 50 | 0 / 0 / **1** (-12) |

- `top7` fails everywhere on fading: a fade that notches the unique tones leaves the six shared
  ones topping, as PLAN.md's stress pair predicted.
- `decode` and `veto` fail only at -12 dB, the weakest cell, not in the loud window the plan
  expected: four errors from three distinct trials (journals; Codex re-derived every count):
  - Moderate clustered, seed 56117 (`veto`): the callee's best template barely clears Z (45.02
    against 44.68; its tone tops 4 of 13 segments), and the best rival found scores 55.13, under
    Z_c (55.42). That rival is provably not the sent word: the sent neighbour (24a65b, class 5, sharing
    segments 0, 3, 5, 10, 11 and 12 with 181090 class 0) is at distance 7, so it scores at most the
    exhaustive distance-7 maximum, 53.39.
  - Poor worst pair, seed 56114 (`veto`): the template at 47.41 (tops 6 of 13), and the best rival
    at 54.39, under Z_c; the searched and audited maxima tie, and the journal does not record which
    word that is.
  - Moderate worst pair, seed 56091 (`decode` and `veto`): the fade made the callee's own word the
    decoder's winner (Z 86.18, topping 8 of 13), so both rules accept it, class 3.
  So in the two veto-only failures the best rival scored under noise's veto level: the veto
  compares a real rival with noise, not with the callee.
- `veto`'s audit changed no `near` decision: the bounded and audited veto agree in all three.
- Per PLAN.md nothing is tuned on these seeds. A rule that compares the callee's template with the
  strongest rival's evidence directly, rather than the rival with noise's Z_c, is a design question
  for a new plan and new seeds.

## The other screens

- Unsafe deaf-after class (accepted below the one sent): 0 in every `pd` cell, every rule; too
  high: 0.
- `null` (400 seeds x 72 windows a branch): 0 acceptances by any rule, either noise branch. The
  callee's 48-template maximum against the union bound of its branch's law, whole-seed bootstrap
  (20,000 draws, seeds in order, one-sided lower limits at 0.05/4 within a branch and 0.05/8 across
  both; analyse.py states the rank convention), per-candidate 1e-1 / 1e-2 / 1e-3 / 1e-4:
  - lead: observed 7.83e-2 / 8.92e-3 / 6.94e-4 / 1.04e-4;
  - known: 8.00e-2 / 9.10e-3 / 6.94e-4 / 6.94e-5.
  No significant excess was detected at either level of correction, conditional on the one shared
  known-noise recording. The lead branch's 3 exceedances in 28,800 windows at 1e-4 exceed the bound's
  rate as observed, with a lower limit of 0: this resolves nothing at that level.

## 99 % points (descriptive, since no arm is admissible)

Success is the callee's address and the caller's deaf-after class; linear between the last grid
point below 396/400 and the first at or above; loud controls excluded. dB, in-band SNR.

| noise, sync | AWGN | Good | Moderate | Poor | Good, clustered |
| --- | --- | --- | --- | --- | --- |
| lead, genie (primary) | decode -14.75, top7 -15.00, veto -14.90 | -5.00, -6.00, -4.67 | -6.00, -6.67, -6.00 | -7.00, -9.29, -7.00 | unresolved |
| lead, real | -14.75, -14.83, -14.90 | -4.00, -5.50, -4.50 | -6.00, -6.25, -6.00 | -6.75, -7.25, -6.75 | unresolved |
| known, genie | as lead, genie | | | | unresolved |
| known, real | as lead, real | | | | unresolved |

- The two noise branches give the same 99 % points: there the template is far above either
  threshold.
- Against the predictions: the template alone (`detect`) reaches 99 % at about -16.1 dB on AWGN
  (predicted -16.7) and -6.7 dB on Good (predicted -8). Success needs another 1-2 dB on AWGN.
- The clustered address never reaches 99 % in -14..-4 dB on Good (its best: 385/400 success, 392
  detected, at -4 dB), as predicted ("its retry carries it").

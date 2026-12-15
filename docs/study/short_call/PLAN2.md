# Short call: a two-hypothesis rule (plan 2, predeclared, for review before any seed)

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
2. **Margins.** For a rival w at Hamming distance k from w0, D(w0, w) = Z(w0) - Z(w) sums only the
   k segments where they differ: the shared ones cancel, whatever the fade did to them. The callee
   accepts only if every rival class clears its margin:
   - the strongest word at distance 7 from w0, other than w0 (exhaustive: the audit's distance-7
     neighbours of the 16, and the callee's own other words): D > delta_7;
   - the decoder's best word at distance 8 or more (and the callee's own other words there):
     D > delta_13.
3. **Undecided** otherwise: no answer; the caller's full CONNECT follows (session.md, The exchange).
   Rejection of a call that is plainly someone else's is the same silence.

**The margin's law.** Under "rival w_s sent it", the signal on the k differing segments sits on w_s's
tones; the callee's tones there hold noise, plus leakage of w_s's own energy (the multipath tail of
a neighbouring segment, or a CFO bin's sidelobe), which is a fraction of w_s's energy on the same
segment. Signal on w_s's tones only lowers D, so the least favourable case is noise alone:
D = (G1 - G2) / (Gn / n), G1 and G2 ~ Gamma(k, 1) independent, Gn ~ Gamma(n, 1) the lead's n = 464 noise
bins (n infinite for the known floor). delta_k solves P(D > delta_k) = alpha / 48 (16 deaf classes
x 3 CFO bins: w0 is chosen among 48). `margin.py` computes it; at k = 7 its law gives 0.01876 at
delta 8 against 0.01864 simulated (2e6 draws).

| alpha | branch | delta_7 | delta_13 |
| --- | --- | ---: | ---: |
| 1e-4 | lead | 21.5652 | 27.2538 |
| 1e-4 | known | 21.1935 | 26.7467 |

**Why the bound holds, and where it needs a measurement.**
- A sent rival w_s at distance 7 from w0 is in the exhaustive set, so the strongest there has
  Z >= Z(w_s), and accepting needs D(w0, w_s) > delta_7: probability at most alpha / 48 per
  hypothesis.
- A sent rival at distance k >= 8: delta_13 >= delta_k (the margin grows with k), so the same holds
  whenever the decoder's best word scores at least Z(w_s). When the bounded decoder misses a weak
  w_s and returns a weaker word, it does not. That is measured, not assumed: the study knows w_s,
  so each trial records Z(w_s), the class comparator's score, and `uncovered` = the comparator
  below Z(w_s). The false-acceptance bound is then alpha + P(uncovered and accepted).
- Leakage is checked by the loud cells (+10, +25 dB), where it is largest in absolute terms.
- The two classes' margins differ, so D against a far word is held to delta_13, the larger. The
  cost is in detection only against far rivals, which under "the callee was called" are noise
  words (the strongest rival there is a distance-7 neighbour sharing six signal tones).

**The target, declared now:** alpha = 1e-4 per call to a neighbour, from the law. The claim the
measurement must support is at most 1e-3 per neighbour call (plan 1's), so the law leaves a
factor of ten for `uncovered`, leakage and the CFO bins' correlation.

**Plan 1's four failures** (illustration only; their seeds set nothing): seeds 56117 and 56114
have D = 45.02 - 55.13 and 47.41 - 54.39 against the rival found, both negative: undecided. Seed
56091 has D = 86.18 - 85.52 = 0.66 against the strongest rival: undecided.

## Runs (new seeds from Mac; one seed per trial, 8 threads)

As PLAN.md (the `pd`, `null` and `near` sweeps, cells, pairings, stress pair and both noise branches),
with the one rule `glrt` and plan 1's three kept only as journal columns for comparison. One rule
is screened, so there is no selection among arms.

- `near`: wrong acceptances (each one false), undecided, and `uncovered`, per cell.
- `pd`: accepted with the right address and class (success), undecided (the fallback rate), wrong
  class (too low: unsafe; too high), per cell.
- `null`: acceptances (expected 0), and D's exceedances against its law at per-candidate 1e-1 to
  1e-4, whole-seed bootstrap as PLAN.md.
- The journal adds, per trial: w0's class, the distance-7 comparator and its Z, the far comparator,
  its distance and Z, both D's, Z(w_s) when a call was sent, and `uncovered`.

## Decision rules (declared now)

- **Screen:** 0 `near` acceptances in every cell (400 trials: the worst cell's risk below 0.746 %
  at 95 % for this one rule), 0 unsafe classes in every `pd` cell, 0 `null` acceptances, and no
  excess of D over its law. Then a frozen confirmation on fresh seeds (Mac), 2,995 trials in each
  `near` cell, 0 acceptances, before any claim of 1e-3 a neighbour call (0 / 2,995 bounds it at
  0.1 %, 95 %).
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
with the law's check), and the new journal columns. Smoke on throwaway seeds 900001+ only.

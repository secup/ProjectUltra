# Short call, plan 2: the `glrt` screen

The screen runs PLAN2.md's one rule, `glrt` (tool as 073ba2be), on seeds 58401-58800: 34 runs,
400 trials per cell, 8 threads, 12:13-12:25. Analysis is `analyse2.py` and `journal_check.py` at
b2c0349d, both fail-closed. The outputs SHA256SUMS hash is
377a128878d0ed0a2198067b3b3920a06851d9b6f0b26ebd7cc4f951b9e4b149 (105 files), and the binary's
sha256 is 939df6bf.

The superseded first screen (58001-58400, the per-bin finalist pool) is sealed unopened, as
PLAN2.md records.

## Verdict: the screen passes

| Criterion (PLAN2.md) | Result |
| --- | --- |
| `near` acceptances, every cell | 0 of 62,400 trials (12 sets x 13 cells x 400) |
| unsafe class (too low), every `pd` cell | 0 (too high: 0) |
| `null` acceptances | 0, lead and known |
| presence maximum over its union bound, joint 0.05/8 | no excess at any level, either branch |
| leakage ratio in loud `near` cells (>= 10 dB) | max 0.0232 (Good, clustered), bound 0.1 |

- Every `near` journal row is valid: the planned seeds, distance 7-13, finite energies, ratios
  equal to their quotients, and genie timing error within half a sample.
- The loud leakage maxima are 0.0014-0.0015 on AWGN and 0.008-0.023 on the fading channels. They
  include noise and selection; the ideal-pair model's geometry gives 4.7e-3.
- `uncovered`: 0-1 per set, 7 trials in all, none accepted. In those trials the sent word
  outscored its class's comparator.
  - 5 were absent (w0 below Z), all at -12 dB: Good random 58491, Good worst pair 58797,
    Moderate random 58615, Poor clustered 58429, Poor worst pair 58723.
  - 2 were undecided: Moderate clustered 58608 at -12 dB, and Moderate worst pair 58540 at -4.
  - (Corrected from "8, every one undecided" after Codex's independent audit.)
- Against plan 1, on the same trials and descriptively: `decode` 0 near acceptances, `veto` 3
  (Good clustered 1, worst pair 2), `top7` 4-72 per set.
- The confirmation's 2,995 trials in each `near` cell (fresh seeds from Mac) follow, before any
  claim of 1e-3 per neighbour call.

## The second result: what it costs

Undecided means silence, then the caller's full CONNECT. Success (accepted, with the right address
and class) out of 400 per cell, glrt / decode (plan 1's bounded decoder):

| SNR dB | AWGN genie lead | Good genie lead | Moderate genie lead | Poor genie lead |
| ---: | --- | --- | --- | --- |
| -16 | 1 / 326 | | | |
| -15 | 37 / 384 | | | |
| -14 | 169 / 400 | 98 / 261 | 77 / 252 | 76 / 249 |
| -13 | 357 / 400 | 142 / 301 | 124 / 291 | 121 / 309 |
| -10 | | 271 / 368 | 256 / 366 | 251 / 376 |
| -7 | | 354 / 392 | 346 / 391 | 364 / 398 |
| -4 | | 386 / 396 | 389 / 400 | 398 / 400 |

Crossings are linear on the contiguous genie lead grid; the controls are excluded and nothing is
extrapolated (Codex's audit corrected the first version).
- **AWGN:**
  - decode reaches 90 % at -15.51 dB.
  - glrt has 357 / 400 (89.25 %) at -13 dB, its grid top, so its 90 % point, and the gap, are
    unresolved: the grid stops 2.51 dB above decode's crossing. That is not a confidence bound.
  - At 50 %: glrt -13.84 dB, decode -17.07.
  - decode's 99 % point is -14.57.
- **Fading, 95 %, decode -> glrt:** about 4 dB.
  - Good -8.875 -> -4.857 (+4.02 dB);
  - Moderate -8.727 -> -4.643 (+4.08);
  - Poor -9.667 -> -6.0 (+3.67).
  - glrt's 99 % point is unresolved on the -4 dB-topped grid for Good and Moderate; on Poor it
    is -4.2 dB against decode's -7.7. Good with the clustered address reaches 367 / 400 at -4:
    unresolved.
- **Branches differ:** real sync adds chirp misses, and the noise scale moves counts.
  - Moderate lead at -12 dB: 180 successes with genie sync, 150 with real sync (67 chirp
    misses, 15 absent, 168 undecided).
  - Poor: 161 against 143.
  - AWGN genie at -14.5: 80 with the lead floor, 91 known.
  - Real-sync misses are failures, reported apart.
- **On genie lead the loss is mostly undecided.**
  - AWGN at -16 dB: 397 clear presence, 396 undecided (394 fail both margins, 1 near only, 1 far
    only), 1 success, 3 absent.
  - At -13 dB the 43 undecided split 30 both, 5 near only, 8 far only.
  - These counts alone do not attribute the loss to distance 7 (Codex); MEMO_DISTANCE.md models
    that.
- PLAN2.md's reading: undecided dominates near the floor, which would point to more address
  distance. Mac decided (MEMO_DISTANCE.md, Decision) to keep d = 7: the short call is faster than
  the full CONNECT above crossovers at or below the full CONNECT's own floors. The 7-segment neighbours' D margin (21.6 at alpha 1e-4) is what the distance buys.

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
- `uncovered`: 0-1 per set (8 trials in all, every one undecided). The sent word outscored its
  class's comparator in those trials, and none was accepted.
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

- On AWGN, glrt's 90 % point is about -13.0 dB, against -15.3 for decode, roughly 2.3 dB. Its
  99 % point lies above the grid's -13 dB top: unresolved. decode's is -14.57.
- On fading, 95 % is reached about 5 dB later: Good at about -5 dB against -10. glrt's 99 %
  point is unresolved on the -4 dB-topped grid for Good and Moderate. On Poor it is -4.2 dB,
  against decode's -7.7.
- The known-floor and real-sync branches read the same within a few trials per cell.
- The loss is undecided, not absent. On AWGN at -16 dB, 396 of 400 calls clear presence and are
  left undecided. At -13 dB, 43 are undecided and none is absent.
- PLAN2.md's reading: undecided dominates near the floor, so on this evidence the short call
  needs more address distance to keep its sensitivity. That is a wire decision for later, not a
  rule change. The 7-segment neighbours' D margin (21.6 at alpha 1e-4) is what the distance buys.

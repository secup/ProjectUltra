# Short call: the address distance (decision memo for Mac)

Inputs:
- the plan 2 screen (RESULTS2.md, seeds 58401-58800);
- session.md's airtimes and exchange;
- two scripts here: `connect_time.py` (the time model) and `distance_model.py` (an idealised glrt
  per code).

No new simulator sweep: one number is missing, and it is named below.

## 1. Connect time: (i) full CONNECT, (ii) short call + glrt + fallback at d = 7, (iii) larger d

Model:
- Delta = E[T_ii] - T_i = p (T_short - T_full) + (1 - p) W, where p is glrt's measured success.
- An undecided call and an absent one both leave the callee silent, so both cost W.
- W is the call, then the caller's wait to its answer deadline, then the chirp's 1.25 s to
  resolve a candidate, after which the full CONNECT keys. The wait is the deaf-after class plus
  2G plus the 1.5 s envelope.
- T_full is the measured exchange (16.74 s PTT, 17.04 s VOX).
- T_short is the call, the answer and frames 3 and 4, plus three gaps (0.47 s PTT, 0.77 s VOX,
  from the measured exchange). Frames 3 and 4 go at 16-FSK short control below the DBPSK floor
  (AWGN -6, fading 0 dB), at DBPSK above.
- Assumed: the answer, frames 3 and 4 and the full CONNECT succeed. Below its floors the full
  CONNECT costs both arms alike; the short path's own frame losses are unmeasured, an optimistic
  assumption for (ii).

| Station | W | Saving per decided call (16-FSK / DBPSK / DQPSK frames) | Break-even p |
| --- | ---: | --- | --- |
| PTT | 4.99 s | 1.81 / 5.22 / 6.93 s | 0.73 / 0.49 / 0.42 |
| VOX | 5.50 s | 1.21 / 4.62 / 6.33 s | 0.82 / 0.54 / 0.47 |

Delta on the screen's curves (genie, lead), in seconds:

| SNR dB | AWGN PTT | AWGN VOX | SNR dB | Good PTT | Good VOX | Moderate PTT | Poor PTT |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| -16 | +5.0 | +5.5 | -14 | +3.3 | +3.9 | +3.7 | +3.7 |
| -15 | +4.4 | +4.9 | -12 | +1.8 | +2.4 | +1.9 | +2.3 |
| -14 | +2.1 | +2.7 | -10 | +0.4 | +1.0 | +0.6 | +0.7 |
| -13.5 | +0.5 | +1.1 | -9 | -0.2 | +0.4 | 0.0 | -0.1 |
| -13 | -1.1 | -0.5 | -8 | -0.8 | -0.2 | -0.5 | -0.7 |
| >= -12 (p about 1) | -1.8 | -1.2 | -4 | -1.6 | -1.0 | -1.6 | -1.8 |
| >= -6 (DBPSK frames) | -5.2 | -4.6 | >= 0 (DBPSK) | -5.2 | -4.6 | | |

- **Crossovers (ii) against (i)**, recomputed independently by Codex (linear, no controls,
  break-even p* 0.7344 PTT and 0.8202 VOX), in dB, PTT / VOX:

  | Channel | Genie | Real sync |
  | --- | --- | --- |
  | AWGN | -13.34 / -13.16 | -13.35 / -13.16 |
  | Good | -9.35 / -8.31 | -9.29 / -8.17 |
  | Moderate | -8.95 / -7.81 | -8.56 / -7.32 |
  | Poor | -9.13 / -8.24 | -8.96 / -8.12 |
  | Good, clustered address | -8.39 / -6.81 | -8.22 / -6.63 |

  - With PTT every crossover lies at or below the full CONNECT's own floors (16-FSK: AWGN -12
    measured 10/10, below that untested; Good -8).
  - With VOX, the fading crossovers sit at -8.3 to -6.6 dB: at or above the Good floor. There the
    short call costs time at the floor: real-sync Moderate VOX +0.29 s at -8 dB, and real-sync
    clustered Good +0.49 s VOX (-0.09 s PTT).
  - These are modelled point estimates over the screen's mix of classes; the sign can turn at the
    floor.
  - Above them (ii) is faster everywhere: by 1.2-1.8 s while frames 3 and 4 need 16-FSK, by
    4.6-5.2 s at DBPSK and 6.3-6.9 s at DQPSK.
  - Below them (ii) costs up to W, about 5 s, on calls that were already at or past the full
    CONNECT's single-shot floor.
- **On your test** (slower than (i) only below about -13 AWGN / -5 Good): (ii) at d = 7 meets it
  on AWGN and beats it on fading. As you put it, that is a time trade, not a safety one.
- **(iii) on AWGN:** a larger d moves the curves (section 2). (13, 5) shifts the AWGN crossover
  to about -14.5 dB, and (13, 3) to about -15.6. Those gains fall where the full CONNECT is
  already past its floor. On fading the shift is the missing number.

## 2. The address code at 13 segments and longer

Today's code is Reed-Solomon (13, 7) over GF(16), MDS, d = n - k + 1 = 7. Its message is a 24-bit
callee hash and a 4-bit class, with A_7 = C(13, 6) x 15 = 25,740 words at distance 7.

`distance_model.py` scores an idealised glrt on AWGN:
- real RS codes over GF(16), with the near class enumerated exhaustively (C(n, k-1) x 15 words);
- the same ordered-statistics decoder (base, singles, pairs among the next three) for the far
  class;
- the margins at alpha / 48 for each code: delta_7..13 = 21.19, 22.23, 23.22, 24.15, 25.05,
  25.92, 26.75 (known floor; they match call_study's pinned values);
- presence at Gamma(n);
- genie timing and one CFO bin.

Calibration: the model's (13, 7) curve is steeper than the measurement. Its 50 % point matches the
measured one (-13.85 dB, known branch) at 0.7 dB of implementation loss. That loss stays fixed
across codes, and only each code's shift against (13, 7) is used.

| Code | d | Address bits | Airtime | 50 % point | 90 % point |
| --- | ---: | ---: | --- | ---: | ---: |
| (13, 7), today | 7 | 24 | 0.832 s | 0 | 0 |
| (13, 5) | 9 | 16 | same | -1.3 dB | -1.1 dB |
| (13, 3) | 11 | 8 | same | -2.5 dB | -2.3 dB |
| (15, 7) | 9 | 24 | +0.128 s | -0.7 dB | -0.8 dB |
| (16, 7), extended (point 0) | 10 | 24 | +0.192 s | -1.0 dB | -1.0 dB |

- The measured AWGN 90 % point is unresolved (89.25 % at -13 dB, the grid top), so the shifts
  are applied to the 50 % point: glrt -13.84 dB against decode -17.07 (genie lead).
  - (13, 5): about -15.1.
  - (13, 3): about -16.3, still about 0.8 dB short of decode at 50 %.
  - The longer codes keep all 24 bits for 0.1-0.2 s of air.
  - GF(16) admits n up to 17 (doubly extended), so (17, 7) d = 11 is also possible; it is not
    modelled.
- **No lever without a wire change:** per-distance far margins (each far distance class its own
  maximum and delta_j, which keeps the bound) gain at most 0.03 in success at any point. In the
  model the cost comes from the distance, not from holding distance-8 words to delta_13.
  - The screen's journals are consistent with that: most undecided calls fail both margins
    together, and the far failures are almost all distance-8 comparators. By themselves they do
    not attribute the loss to distance 7 (Codex).
- **What a longer code must buy (Codex):** t seconds added to both the success and fallback
  paths cost exactly t on average. To beat d = 7 where frames 3 and 4 need 16-FSK, a code must
  raise p by more than t / (W + saving): for (16, 7)'s +0.192 s, 2.82 percentage points (PTT) or
  2.86 (VOX), before any loss on later frames.
- **The missing number:** the shift on fading, where the cost is largest (about 4 dB at 95 % on
  fading). The idealised model does not cover fades, so this needs call_study generalised to (n, k)
  and one pd sweep per candidate code on Good, Moderate and Poor (about 10 minutes each here),
  before a wire decision.

## 3. What an address collision costs

- **Nothing irreversible.** Frame 3 carries both hashes under the pair key, and "a session
  delivers nothing irreversible before the peer's Ident verifies its hash" (session.md). The
  answer is a (14, 8) code of the answerer's full 24-bit hash, its deaf-after and the rung. The
  caller tests only the answers of the address it called. So a station that shares only the
  short address answers with a different codeword, which the caller's test rejects. That is
  another neighbour test, on the (14, 8) code's distance 7; its rule is not yet specified.
- **The cost is airtime and a retry:**
  - The colliding station keys a 2.117 s answer: a false wake, and QRM on the band.
  - If the true callee also answers, the two answers overlap at the caller, which may decode
    neither and fall back to the full CONNECT (about W + T_full).
- **Probability per call**, that at least one of M other active stations in range shares the
  callee's short address: 1 - (1 - 2^-b)^M, about M / 2^b. M = 50 is a busy band in range; 200
  is pessimistic.

| Address bits (code) | M = 50 | M = 200 |
| --- | ---: | ---: |
| 24 ((13, 7), (15, 7), (16, 7)) | 3.0e-6 | 1.2e-5 |
| 16 ((13, 5)) | 7.6e-4 | 3.0e-3 |
| 8 ((13, 3)) | 0.18 | 0.54 |

- So 16 bits is cheap: under 1 call in 300 wakes a stranger even at M = 200.
- 8 bits is not: 18-54 % of calls would key a stranger's answer, a cost to the band, not only to
  this link.
- The 24-bit hash itself collides with probability 6e-5 per station among 1000 (session.md).

## Reading

- **(ii) at d = 7 is worth keeping on time alone.** It is faster above every crossover, and the
  crossovers sit at the full CONNECT's floors.
- **If the floor matters,** the codes worth a fading measurement are:
  - (13, 5): -1.1 dB on AWGN, a 16-bit address, a cheap collision cost;
  - (16, 7): -1.0 dB, 24 bits, +0.192 s of air.

  (13, 3) buys the most, -2.3 dB, but its 8-bit address makes false wakes routine.
- A code change retires the plan 2 confirmation, so the fading sweep comes first.

## Decision (Mac)

- **Keep RS(13, 7), d = 7. No wire change.** The short call is faster than the full CONNECT
  everywhere above crossovers that sit at or below the full CONNECT's own floors. A better code
  buys about 1 dB of short-call sensitivity, only where the full CONNECT barely works. That does
  not pay for a wire change, a retired screen and, for (13, 5), 16-bit addresses.
- **The fading shift measurement is skipped.**
- **The confirmation runs** on seeds 58801-61795, 2,995 per near cell, with the screened binary.

## Open item, with its trigger

- **Trigger:** the full CONNECT's floor moves down (the bottom-rung work aims at about -16 dB).
  - The -16 to -13 dB band then becomes the short call's costly zone: up to about W = 5 s of a
    17 s connect, never a failure.
- **Then the cheaper lever comes first:** a caller that already knows the path's SNR (a redial, a
  monitored station) skips the short call below its measured 90 % point.
- Code distance comes second.
- **Also open, before the short call ships:** the answer's neighbour test. The answer is a
  (14, 8) code with d = 7, so a colliding station's answer at distance 7 is the same problem on the
  caller's side. Its rule (presence, a GLRT margin against the strongest distance-7 answer word
  and the far class, undecided meaning no session) and a screen with fresh seeds are planned
  after this confirmation.

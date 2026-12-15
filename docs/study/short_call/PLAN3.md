# Short call: the answer's neighbour test (plan 3; approved by Mac with two conditions)

Mac, after the address-distance decision: the caller accepts only answers from the address it
called, but the answer is a (14, 8) code with d = 7. So an answer at distance 7 from one of the
called address's answers is the call's neighbour problem on the caller's side. This plan gives the
answer plan 2's rule, built the same way, and a screen of the same structure. It runs after plan
2's confirmation, on fresh seeds from Mac.

## Re-based on plan 2's ruling (n = 87, the matched per-bin reference)

Plan 2 settled the call's reference: **local87**, each tone's own bin and its two neighbours over the
29-segment lead (n = 87), measured at each trial CFO bin; fitted is deleted, flat is not used. This
plan follows the same model; what follows supersedes the fitted / flat / 224-bin text below wherever
they differ.
- **The answer's reference has no lead and no own bin.** The caller hears again only after its
  deaf-after, and the answer tone's own bin carries the answer. The reference is the call bank's
  bins during the answer's 14 segments, which are interleaved: with 15.625 Hz bins (3072 samples)
  each answer tone sits 4 bins (62.5 Hz) above one call tone and 5 bins (78.125 Hz) below the
  next. The top answer tone (2640.625 Hz) has a call tone only below it (2578.125 Hz).
- **So its n and its bias differ from the call's, and are derived, not copied:** the local analogue
  (each answer tone's neighbouring call tones and their +-1 bins, two-sided except the top tone)
  gives n = 84 per tone (42 at the top), but the neighbours are 4-5 bins away, not adjacent: an IF
  tilt or edge between them, the answer's own skirt in them, and the top tone's one-sided estimate
  are each a bias the call's own-bin reference did not have. **Codex derives the reference (which
  bins, n per tone, the skirt and tilt bias) and its pins (Z_a, delta_7, delta_14 over the 768
  hypotheses) the same way it derived plan 2's, before any answer seed.** The margins table below
  is the old 224-bin and known-floor scalar law, kept only as a lower bound on what that derivation
  gives.
- **Chains and tilts as plan 2's confirmation:** none, the 150 and 300 Hz IF (300-2700 Hz), and the
  150 Hz IF tilted +-3 and +-6 dB (sim's IF tilt, #248, `--if LOW:HIGH:TRANSITION:TILT`); the
  receive chain's memory is guarded from the reference as plan 2's tool does (kNullGuard). The
  claim is stated at the tilts run.
- **Run lists, re-based:** the cells of "Runs" below, each with the single derived reference (no
  "both noise references"), on every chain and tilt above, glrt with the derived pins; the decision
  screen at 400 per cell on seeds 61801-62200; its reader frozen before any table, as plan 2's
  decision.py / confirm3.py; then a confirmation at 2,995 per near, far and role cell on fresh seeds
  from Mac.

## The answer (session.md, The exchange)

- The answer is the callee's own chirp, then a (14, 8) Reed-Solomon code over GF(16): six hash
  nibbles, the callee's deaf-after (4 bits) and the rung it names for frame 3 (4 bits). That is
  14 segments of 64 ms on the answer bank, 62.5 Hz above the call's tones.
- The caller knows the hash it called. Its candidates are the 256 answers of that address (16
  deaf-after values x 16 rungs), at 3 CFO bins: 768 hypotheses, against the call's 48.
- **What the test can and cannot separate:**
  - It can separate answers from another address, by the code's distance.
  - It cannot separate a station with the same 24-bit hash: its answers ARE the called address's
    codebook. Frame 3 (both hashes under the pair key) and the `Ident` catch that case, and
    nothing irreversible happens before the `Ident` (session.md).
  - The per-call probability is about M / 2^24, 3e-6 at M = 50 (MEMO_DISTANCE.md).

## The rule (`glrt`, as plan 2)

w0 is the strongest of the address's 256 answers over the 3 bins. Z(w) is the sum over the 14
segments of the normalised energy on w's tones.

1. **Present:** Z(w0) >= Z_a, with the noise law's quantile at 1e-6 per candidate over the 768
   templates.
2. **Margins**, D = Z(w0) - Z(w), each rival at its own best bin, with w0 at that bin (plan 2's
   amendment, and its corrected far pool). Both must clear:
   - **near:** the strongest of the 51,480 words at distance 7 from w0, C(14, 7) x 15, all
     enumerated: D > delta_7;
   - **far:** the strongest of every candidate the decoder generates at any bin, at distance 8 or
     more, with the address's other 255 answers (by enumeration, 210 at distance 13 and 45 at
     14): D > delta_14.
3. **Undecided otherwise:** no session. The caller falls back to the full CONNECT, as for a
   missing answer.
4. **Role:** both banks are fitted at every candidate, as session.md requires. The answer bank
   must win, and an ambiguous candidate is rejected before the rule.

**Margins** (margin.py's law, alpha = 1e-4 over 768 hypotheses; a 14-segment answer):

| Noise reference | delta_7 | delta_14 | Z_a (presence, 1e-6 / 768) |
| --- | ---: | ---: | ---: |
| 224 bins (the call bank's 16 tones x 14 segments, during the answer) | 25.827735 | 33.244488 | 52.771561 (F(28, 448) x 14) |
| known floor | 24.723338 | 31.696102 | 48.729763 (Gamma(14)) |

- They are larger than the call's (21.57 / 27.25 lead) because of the 16x larger hypothesis set:
  that is the price of the answer's 8 payload bits.
- The source pins them rounded up and checks them against the law at startup, as plan 2.

**The caller's noise reference (Mac: the call bank during the answer, under condition 1).** The
per-tone model is the one plan 2's amendment chooses for the call (fitted or local, by its screen),
so both banks use one model; the text below is written for fitted, local's analogue being each
answer tone's two neighbouring reference tones.
- The caller has just keyed its call. It hears again only after its deaf-after, and then waits at
  most the 1.5 s envelope, so a 2 s idle lead like the callee's is not available.
- The reference is the call bank's 16 tones over the answer's own 14 segments, 224 bins. It is
  concurrent, so it tracks HF's moving floor (QRM, static crashes), which a pre-chirp gap cannot.
  A loud answer, or an overlapping caller, only inflates it: a raised estimate lowers every
  normalised energy, so D shrinks and less is accepted.
- **Spectral position (condition 1): interleaved, not disjoint.**
  - The call tones are 468.75 + 140.625 i Hz and the answer tones 62.5 Hz above each (531.25 to
    2640.625 Hz). So every answer tone sits between two reference tones, 62.5 Hz above one and
    78.125 Hz below the next, across the same 2.2 kHz span.
  - A flat average is still wrong under a tilt. A radio's SSB filter tilts several dB across the
    passband, and shapes the signal and the antenna's noise alike: each tone's own SNR is
    unchanged, but the noise level per tone is not. A single mean then makes high-gain tones read
    above 1 under noise. That inflates presence, and biases D wherever w0 and a rival differ on
    tones from different ends: the non-conservative direction.
  - So the reference is fitted, not averaged. The 16 reference tones' means over the 14 segments
    are fitted as a straight line in dB against frequency, and each answer tone is normalised by
    the fit at its own frequency. That removes a linear tilt, interpolating between neighbours
    62.5 and 78.125 Hz away, and spends 2 of the 224 degrees of freedom.
  - The fitted normalisation has no exact law. The margins keep the 224-bin values above, an
    approximation that the null and tilt cells check.
  - A per-tone local reference (the two neighbouring reference tones alone, 28 bins) would follow
    any shape, at a far heavier tail; it is the fallback if the tilt cells show an excess.
- **The tilt model:** sim's IF filter (`sim/if_filter.hpp`) is flat in its passband and has no
  tilt. The tilt cells need one: a linear-in-dB slope over the passband, applied to the received
  audio (signal and noise alike). Mac decides whether it belongs in sim or study-local.

**Leakage:** plan 2's analysis carries over, with Codex's certificate (k = 7 to 13). The answer's
far class reaches k = 14, so the certificate is extended to k = 14 before the screen (condition 2),
at the answer's margins and both references. The geometry is the same: tones 140.625 Hz apart within a bank, genie or chirp
timing. The journal records the same ratios.

## Runs (screen seeds 61801-62200 from Mac, after the (13, 7) reproduction; 400 per cell)

- **pd:** the called station answers, with a random deaf-after and rung. Cells: AWGN, Good,
  Moderate, Poor; genie and real sync; both noise references. The same grids as plan 2's pd.
- **near:** a station of another address answers someone, and its answer lies at distance 7 from
  one of the called address's answers.
  - Pairs: random, the stress pair (the largest shared/unique phasor gap at the channel's delay,
    as plan 2) and the clustered address.
  - Grid -12 to +10 and +25 dB.
- **far:** a random other address's answer, as a third party's answer heard in the envelope.
  Same grid.
- **null:** noise only, on the answer bank, with per-seed counts as plan 2.
- **role:** a call (the call bank) in the answer window, at the near grid's loud cells: it must
  never be accepted as an answer.
- **tilt (condition 1):** pd and near (random and stress pair) behind an IF passband tilted +-6 dB
  across 0.3-2.9 kHz (both signs), and null behind the same, on both sync branches. Here "6 dB"
  stands for "several"; the value is to be set with Mac.

**Decision rules (declared now):**
- 0 acceptances in every near, far and role cell;
- 0 acceptances in null;
- no joint 0.05/8 excess of the presence maximum over its union bound;
- the loud cells' leakage ratio below 0.1.

Then a confirmation at 2,995 per near cell on fresh seeds. The fallback rate (undecided) is the
second result, per cell.

## Code, before any seed

- call_study generalised to (n, k) and a bank offset: the signature, encode, neighbour
  enumeration, the decoder and the margins, by parameters.
- The answer mode measures noise as proposed above.
- Smoke on 900001+ only.
- The call's results must reproduce bit for bit at (13, 7) on the call bank. That is checked
  against plan 2's screen journals at a few seeds before the answer runs, so the generalisation
  cannot move plan 2's rule.

## Review findings to fold in before any code (Codex 124139, 124326, 124402)

- **Pins:** delta_14 rounds up to 33.244488 (224) and 31.696102 (known); the earlier decimals
  exceeded the tail budget by about 1.2e-7 and 1.5e-7 relative. With these, the leakage certificate
  (condition 2) passes k = 7..14 for the flat and known scalar references at eps <= 0.1, nominal
  and at 0.8x / 1.2x. It does not cover the fitted reference.
- **The reference per CFO bin:** R_b is measured at each trial bin b, on the same 14 segments and
  shift as the answer bank at b. Normalised scores are maximised at that same R_b; raw energies are
  never maximised first and divided after.
- **The fitted reference is not conservative:** 39 of its weights are negative (+10 dB on the first
  reference tone lowers the top answer tone's prediction by 1.13 dB). The top answer tone (2640.6 Hz)
  lies beyond the last reference tone (2578.1). The per-tone reference stays open until plan 2's
  amendment derives a law (see there).
- **pd:** declare the legal frame-3 rung map and invalid-value handling. Zero unsafe accepts (a
  wrong rung, a deaf class too early); a success needs both nibbles. Count misses, role rejects,
  absent, undecided and wrong accepts apart. State the grid and whether any power target is claimed
  (an always-silent detector passes the negative controls).
- **Role:** declare the role score across unequal durations (13 vs 14 segments), the tie policy and
  the required last answer segment. Test a punctured overlap, a truncated last segment, swapped
  banks, loud mismatches and opposite-role interference at the envelope edge. Add +10/+25 pd
  controls.
- **near/far:** classify against the selected w0, not the planted pair. Log distances to both, every
  generated word rescored at all bins, the true score, uncovered and accepted (far too). The stress
  enumeration is 3432 x 15 (7 shared, 7 unique). Keep real misses apart.
- **null:** 60 s holds 66 disjoint 0.896 s windows. 768 is per candidate, not per envelope. Fixed-window
  maxima before role and presence are kept apart from the caller's all-candidates verdict over an
  envelope. Pin the joint family across chains, levels and syncs (0.05/8 covers 2 x 4 only).

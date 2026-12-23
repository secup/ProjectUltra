# fec

## Purpose

Forward error correction for every frame. Control and data frames, the short call's frames 3 and 4
included, are one turbo codeword each, rate-matched to the frame's exact air-bit count, checked by
wire's CRC. The one exception is the short call's two signatures: a ReedSolomon16 code each (The
signatures' code), decoded only with the awaited station's hash known and checked by the code
itself, with no CRC. A `Codec` encodes an information block into one frame's air bits and decodes
soft air bits back, for either family.

`fec` knows no frame types, no CRC and no whitening. Those are `wire`'s.

## Interface

- `fec/llr.hpp`: `Llr` (float, positive = bit 0).
- `fec/codec.hpp`:
  - `CodeSpec {info_bits, air_bits, family}` and `isValid`. Equality compares the entire code: both lengths and the family.
  - `Codec`: built once per session configuration from a valid spec; every call goes to its
    family's code, `TurboCode` (turbo.hpp) or `Rs16Code` (rs16.hpp). `encode(info, air)` and
    `decode(air_llrs, check, info, known = {}, air_posterior = {}) -> DecodeOutcome`.
  - `air_posterior`: the decoder's final a-posteriori LLR of every air bit, for data-aided
    channel re-estimation (rx/phy). See Soft output on the coded bits.
  - `InfoCheck`: the caller's test of a candidate information block (a function pointer and a
    context; nothing allocates).
  - `KnownBits {values, mask}`: information bits the receiver knows before decoding, anywhere in
    the block (a bit of `mask` set: that bit of the block is `values`'s).
  - `DecodeOutcome {stop, iterations, half_agreement}`. `stop` is one of:
    - `Accepted`: the check said yes;
    - `Converged`: the decisions stopped moving and the check refused them;
    - `Exhausted`;
    - `NoEnergy`.

## Invariants

- **One check, owned by the caller.** The decoder asks the `InfoCheck` on each iteration's hard
  decisions and stops at the first yes. `wire` passes its CRC check, seeded with the pair's key.
- **Hard decisions on every outcome.** A refused block still comes back. `wire` uses it to read a
  converged block's CRC (the monitor's key recovery); `rx` uses it as evidence.
- **Known bits stay information bits.** A caller passes what it knows as a mask over the information
  block, so the known fields may lie anywhere. For the descriptor, `wire` supplies the whitened
  bytes 0-8 that the receiver knows; a caller awaiting a ConnectAck knows all but its five field
  bytes and the CRC (248 of 320 bits). `fec` holds
  those bits as certain a-priori evidence on the systematic input, so they stay correct wherever rate
  matching repeats, permutes or omits them. No caller sees the air layout.
- **Deterministic tables.** Every pseudo-random table (interleaver, rate matching, channel permutation)
  comes from integer-only SplitMix64 with fixed domain seeds, never from `<random>`. Library shuffles
  differ between platforms, and two stations must build the same code. Tests pin a digest per table.
- **No allocation in `encode` or `decode`.** Tables and workspace are built in the constructor, on the
  control thread, when a configuration changes.
- **No clip and no scale in `fec`.** Max-log-MAP is invariant to a uniform LLR scale. Calibration
  belongs to the demodulator (`phy`).

## Physics relied on

- **The code:** a PCCC of two 8-state recursive systematic convolutional encoders, feedback 13 and
  parity 15 (octal), each terminated in 3 steps (12 tail bits, never punctured). The interleaver is
  S-random, its spread near 0.4 sqrt(K/2) or above, and refuses the code's short words (The interleaver).
- **Rate matching** selects parity evenly (a Bresenham pattern) and repeats systematic bits first below
  R1/3. A frame-wide channel permutation then spreads every part of the codeword over the frame. That
  permutation is the interleaver against fades and carrier nulls; no other bit interleaver exists.
- **The decoder** is max-log-MAP with extrinsic scale 0.75 and 16 iterations. The scale corrects
  max-log's overconfident extrinsic information (J. Vogt and A. Finger, "Improving the max-log-MAP
  turbo decoder", Electronics Letters 36(23), 2000, which finds 0.7 near-optimal). The constant lands
  with that citation and its measurement.
- **Why one codeword per frame:** a frame of several short codewords fails if any one fails, and a
  short code sits further from capacity.
- **Why turbo for control frames too.** Measured against normalised min-sum LDPC (N = 648, its factor
  swept 0.6-1.0, the best kept), BPSK/AWGN, Eb/N0 per useful information bit, 4000 frames per point
  (#42):

  | Frame | Turbo | LDPC | Turbo's lead at 1 % FER |
  | --- | --- | --- | --- |
  | Short, 160 bits | 160 -> 648 | 1 x R1/4 | about 0.25 dB |
  | Long, 320 bits | 320 -> 648 | 1 x R1/2 | about 0.05 dB |
  | Robust long, 320 bits | 320 -> 1296 | 2 x R1/4 | about 0.75 dB |

  - Turbo leads by 0.3-0.5 dB at 10-30 % FER, where a connect at the floor lives.
  - Turbo's floor is 3-4 x 10^-4 at 3 dB Eb/N0 (40,000 frames), below the rate at which ARQ notices.
  - Both families sit 0.9-1.6 dB above the normal-approximation bound at these lengths. One family is
    kept, not two.

### The interleaver

A wrong word of low weight sets an error floor: at a high enough SNR it is what is left, and no
decoder removes it. This code's come from three families. Its encoders have period 7: input ones a
multiple of 7 apart return an encoder to state zero.

- **A pair** 7m apart whose places are 7n apart: short in both parities.
- **Two pairs that are two pairs** in the other encoder as well, four distances in all.
- **One bit near both ends,** ended by the two tails before it has built much parity.

An S-random draw alone holds hundreds. This one refuses:

- pairs with m + n up to 12 (6 for the 56-bit block);
- chains whose four distances, in periods, add to at most 4 to 12, more in a longer block
  (`KnownDraw::rules`);
- a bit whose distances to the two encoders' ends, itself counted in both, add to at most
  sqrt(K/2) rounded down.

It fills the places from the end, where the last rule leaves the fewest values, each with the first
value of a shuffled pool that the places filled so far allow. Each block in use has its rules, spread
and attempt frozen, picked by the weights below among those searched, so a station builds one draw.
Any other length takes the strongest of a few rules that a draw completes, down to a plain
permutation. The largest block in use, 11664 bits, built in 12 to 13 ms on a desktop core (Release,
best of five builds); a slow station's time is not measured. A sender keeps its encoder from burst to
burst.

Weight on the air of the lightest known word of the three families, before and after, one code per
block:

| Block | Before | After | | Block | Before | After |
| --- | --- | --- | --- | --- | --- | --- |
| 56/240, tone ACK | 14 | 22 | | 3456/5184, rung 6 | 7 | 13 |
| 160/224, short call | 3 | 5 | | 3888/5184, rung 7 | 4 | 9 |
| 160/336, short call | 8 | 14 | | 5184/7776, rung 8 | 8 | 13 |
| 160/648, descriptor | 16 | 20 | | 6912/10368, rung 9 | 8 | 13 |
| 320/1344, Connect | 17 | 33 | | 7776/10368, rung 10 | 5 | 9 |
| 480/1120, rung 2 | 11 | 27 | | 8640/12960, rung 11 | 8 | 14 |
| 1296/5184, rung 4 | 19 | 30 | | 10368/15552, rung 12 | 7 | 13 |
| 2592/5184, rung 5 | 12 | over 26 | | 11664/15552, rung 13 | 5 | 9 |

Frames lost of the same payloads and noise on ideal cells, by a second decoder written apart from
this one (log-MAP, 16 iterations):

| Block | Es/N0 per air bit | Frames | Before | After | Only before | Only after |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1296/5184, rung 4 | -2.0 dB | 16,000 | 155 | 28 | | |
| 320/1344, Connect | -4.5 dB | 80,000 | 254 | 132 | 236 | 114 |
| 160/672, short control | -4.4 dB | 60,000 | 485 | 451 | 432 | 398 |
| 56/240, tone ACK | -3.94 dB | 100,000 | 1,157 | 1,001 | 959 | 803 |

"Only before" are the frames the old draw lost and this one did not, "only after" the reverse. Their
difference is 6.5 standard errors for the Connect, 3.7 for the tone ACK and 1.2 for the short
control, which shows nothing; rung 4's is at least 9. Rungs 6 to 8 and 11 to 13 showed nothing
either, at 10 and 1 % loss of 2,000 and 5,000 frames. The short call's 160/224 and 160/336 were
counted only during the search, where no draw stood out.

These are losses on ideal cells. The receiver's own decoder is max-log and stops early, and a real
channel is not ideal cells, so they do not say what a call gains. The algorithm is unchanged.

## What v2 drops

- **LDPC entirely:** control frames, data frames, the carrier interleaver that served them, and every
  matrix. One code family serves every frame but the two signatures.
- **Multi-seed CRC checks and seed solving inside the codec.** A key is `wire`'s: the hard
  decisions suffice. (v1's "air posterior" output was dropped too; it came back for a new
  consumer, data-aided channel re-estimation: Soft output on the coded bits.)

## Soft output on the coded bits

The candidate it serves: soft data-aided re-estimation of the channel on near-threshold frames
that failed (rx/phy). It needs, for every air bit, the decoder's belief after its last
iteration. The user approved data-aided estimation for the estimator work; this output merges
only if the soft candidate wins the measurements.

- **What exists.** Each iteration's second constituent pass gives the information bits'
  posteriors (`app2`), and the hard decisions come from them. No pass computes a parity bit's
  posterior: the backward pass keeps the best path through each input value only.
- **API.** One optional output on `decode`: `std::span<Llr> air_posterior` (air_bits entries,
  in air order; empty: not computed, no cost).
  - Written whatever the stop: Accepted, Converged, Exhausted. NoEnergy leaves it zero.
  - Each entry is the posterior of the air bit's decoder slot: systematic, parity 1, parity 2 or
    tail. A repeated slot gives every copy the same value; a punctured slot is on no air bit.
  - Extrinsic on air bit a = `air_posterior[a] - air_llrs[a]`, the caller's subtraction. The
    estimator decides which it wants. Re-estimating on the posterior lets a wrong decision confirm
    the estimate that produced it; the subtraction removes the bit's own channel reading from its
    posterior's direct term (the turbo principle), but not from what it fed the other bits over
    the iterations, which comes back through them. Measured (Codex on 5e241f86, failed frames,
    BPSK/AWGN): the sign of posterior - input disagreed with the posterior of a decode with that
    one input erased on 8-26 % of sampled bits (R1/4 at 0.5 dB about 10 %, R1/2 at 0.5 dB about
    25 %). So the extrinsic is not a leave-one-out reading; an estimator that needs one judges on
    held-out observations or the next frame. On a repeated slot, the subtraction removes this
    copy's reading only: the slot's channel value is the copies' sum.
  - Known bits come back infinite, as the decoder holds them.
- **How.** `siso` takes an optional `SisoCoded` (two K + 3 spans). When it is given, the
  backward pass also keeps the best path through each parity value (same metrics, one more max
  per branch) and writes the 3 terminating steps' systematic posteriors too. With
  `air_posterior` asked for, decoder 2's every pass writes them (its last pass is the
  decisions'), and after the loop one more constituent-1 pass runs with the final prior, so
  parity 1 is as fresh as parity 2. Then the slots' posteriors go out in air order through
  `air_slot`. The workspace grows by four K + 3 float arrays and the inverse interleaver at
  construction; nothing allocates in `decode`.
- **Calibration.** Max-log-MAP overstates its LLRs: the extrinsic is scaled by 0.75 for that
  reason (`kExtrinsicScale`). A soft symbol built as tanh(L/2) from raw posteriors is
  overconfident by the same mechanism. The study calibrates |L| bins against error rates on AWGN
  and fading before trusting the posteriors; that is rx/phy's, not a constant in fec.
- **Where it matters.** An accepted frame needs none of this: its CRC passed, so `encode` of its
  information bits gives the sent air bits exactly (to the CRC's 2^-32), and re-estimation can
  treat them as certain. Only failed frames need soft output, and there the decoder is least
  sure. `half_agreement` already says how far a failed decode got.
- **Cost, measured** (scratch build of this decoder, MSVC Release, one core of a shared machine,
  best of repeated trials; a failed decode runs all 16 iterations):

  | Code (air, rate, K) | One iteration | One constituent pass | With parity kept |
  |---|---|---|---|
  | 5184, R1/4, 1296 | 171 us | 77 us | 78 us (+2 %) |
  | 5184, R1/2, 2592 | 319 us | 153 us | 155 us (+2 %) |
  | 5184, R3/4, 3888 | 476 us | 232 us | 233 us (+1 %) |
  | 15552, R1/4, 3888 | 709 us | 227 us | 233 us (+3 %) |
  | 15552, R1/2, 7776 | 964 us | 461 us | 466 us (+1 %) |
  | 15552, R3/4, 11664 | 1451 us | 685 us | 698 us (+2 %) |

  - The soft output costs the extra constituent-1 pass (about half an iteration) plus 1-3 % of
    decoder 2's passes: about 3 % of a failed 16-iteration decode. Measured on the built decoder
    (whole decodes with and without it, best of 10): -17 % to +6.5 % over the six codes, within
    the shared machine's run-to-run noise.
  - What the candidate really costs is the second decode after re-estimating: up to 16 more
    iterations, 23 ms at 64QAM R3/4. Against a wideband member's ~1 s of air, one core keeps up
    with a re-decode of every failed member many times over.
- **Tests** (`tests/fec/test_codec_posterior.cpp`): every air bit's posterior is the bit sent,
  checked on erased bits of every slot kind (all tails erased; one in 5 of the rest at the lower
  rates) at punctured and repeated codes; a repeated slot's copies share one value; the stop,
  iterations, agreement and decisions are the same with and without the output, over Eb/N0 from
  hopeless to clean; an accepted noisy frame's posteriors correct every wrong channel bit; known
  bits are infinite; NoEnergy leaves zeros. Mutations caught: the systematic not deinterleaved,
  parity 1 read from decoder 2, the two tails swapped, a tail's x and z swapped, no final
  constituent-1 pass.
- **Owed to the consumer:** calibration curves of |L| against error rate on AWGN and fading
  (rx/phy's).

## The signatures' code

`fec/rs16.hpp`. The short call's first two frames are signatures, not coded control frames: a
call (`kCallSignatureCode`, 28 info bits: the callee's hash and its deaf-after class) and an
answer (`kAnswerSignatureCode`, 32: the answerer's hash, its class and frame 3's code; layouts in
wire/signature.hpp). `CodeSpec::family` selects the code (`CodeFamily::ReedSolomon16`), so a
signature rides the receiver's one path: a spread frame behind a chirp, its soft bits decoded by
`Codec` like every other frame. `infoBytes` and `airBytes` size their blocks (28 and 196 bits are
not whole bytes).

- **The code.** Reed-Solomon over GF(16) (x^4 + x + 1, alpha = 2): a call RS(14, 7), distance 8,
  an answer RS(14, 8), distance 7, both the (15, k) code shortened, generator roots alpha^1 ..
  alpha^(n - k), systematic. The codes nest (the call's inside the answer's), so every call word
  was an answer word (Codex): every word is offset by the coset g(n - k - 1), the generator one
  degree down, which touches the parity only. A call word and an answer word then differ by a
  nonzero word of the (14, 9) code: in at least 6 symbols, the most any coset gives (the covering
  radius of the answer's code is n - k = 6).
- **The inner code.** Each symbol is sent as a 14-bit word of the simplex code without its last
  column (bit j of nibble v: the parity of v & (j + 1)), two words 7 bits apart: 196 air bits,
  14 spread blocks, 101,632 samples. The length is forced by the reply: the chirp detector reports
  a chirp no sooner than 98,585 samples after it (sync.md), and a frame shorter than 13 blocks
  cannot be answered on time; 14 blocks leave 5,043 samples. The 56-bit word without the inner
  code fails the lag by 25,662 samples, and its detection, +5 dB per air bit, would make it the
  weakest frame of the exchange.
- **The decode needs the hash.** A receiver knows the station hash it expects (its own for a
  call, the callee's for an answer): at most 8 information bits are free (16 call candidates; 32
  answers once wire's parse refuses the reserved codes). Every candidate the check accepts is scored
  by its word's log-likelihood; the best is accepted when no other word of either code can score
  within T = ln(candidates / 1e-4) nats of it. Any other word differs from it in at least 6
  symbols (the guard), so none scores above the best plus the sum of its 6 largest per-symbol gaps
  (a symbol's best other value less its own), and every positive gap beyond: a codeword r sent
  passes for c only if p(y | c) / p(y | r) >= e^T, which has probability at most e^-T under r. So
  another station's signature, or the other kind of this station's, is accepted at most 1e-4 of
  the time on calibrated LLRs, and a signature faded in 6 symbols is refused (undecidable at that
  distance). Without known bits the decode refuses: 2^28 is not a search.
  For each scored search, `DecodeOutcome::margin` reports the negative of that bound
  minus T in nats. Zero and positive margins pass. An unscored search (no energy,
  too many free bits or no eligible word) and a turbo decode leave it empty.
  The comparison itself still uses the original score and T.
- **1e-4 is the operator's number.** A false call keys the callee's transmitter uninvited. A
  station taking calls beside a busy QSO hears a chirp about every 10 s (360 an hour), and each is
  read as a signature. At most one uninvited key-down a day is 1 / (24 x 360) = 1.2e-4 a decode.
  The bound covers signatures only: the first 196 bits after another frame's chirp (a control, a
  data member) are no codeword, and their rate is measured (docs/study/short_call, question 1).
  The soft bits' calibration is measured there too.
- **Measured** (calibrated BPSK LLRs, 400 trials, `test_rs16.cpp`): a call is detected 400/400 at
  -2 dB Es/N0 per air bit and 242/400 at -4 (294 at 1e-3's threshold). Frame 3 decodes 99 % at
  about +2.7 dB (160/224) and -0.9 dB (160/336) on the same model, every spread air bit carrying
  the same energy. 0 of 4,000 foreign calls accepted from -2 to 10 dB. The spread modem's and
  fading's numbers are the study's (docs/study/short_call).

## Tests

`tests/fec/`:

- **Round trips:** every geometry the PHY and `wire` produce, from the 160-bit control frame to the
  largest data frame, noiseless, decoding in one iteration.
- **Pinned table digests** per (K, N).
- **Error-rate curves vs bounds on BPSK/AWGN**, within standard-error bounds:
  - R1/2 and R3/4 at 8 codewords' length: FER <= 10 % at 2.0 and 3.8 dB Eb/N0, >= 80 % at 0 dB;
  - the control frames at the table's points.
- **Invariances:** decode result unchanged under a uniform LLR scale; `NoEnergy` on all-zero LLRs; the
  all-zero codeword decodes; 20 % erasures still decode at R1/2.
- **Known bits:** each frame is decoded on the same noisy LLRs free and with what the receiver
  knows (paired). The descriptor's 72-bit prefix (160/648): 26 vs 159 failures of 400 at 0.5 dB,
  about 0.8 dB. A ConnectAck's scattered 248 of 320 (320/1296): 30 vs 399 at -1.0 dB, about 2 dB
  at 10 % FER and 2.6 dB at 50 %. The test pins both masks' bit counts. Known bits come back as
  given wherever they lie, even against contradicting soft bits.
- **Check contract:** the decode stops at the first accepted iteration, and a check that never accepts
  ends in `Converged` or `Exhausted` with the hard decisions filled.

# fec

## Purpose

Forward error correction for every frame. A `Codec` encodes an information block into one frame's air
bits and decodes soft air bits back. There are two code families behind one interface:

- a **turbo code** for data frames, one codeword per frame, rate-matched to the frame's exact air-bit
  count;
- the **LDPC code** (N = 648) for control frames.

`fec` knows no frame types, no CRC and no whitening. Those are `wire`'s.

## Interface

- `fec/llr.hpp`: `Llr` (float, positive = bit 0) and `hardBit`.
- `fec/codec.hpp`:
  - `CodeSpec`: a `TurboCode {info_bits, air_bits}` or an `LdpcCode {rate, codewords}`; `isValid`,
    `infoBits` and `airBits` on it.
  - `Codec`: built once per session configuration from a valid spec. `encode(info, air)` and
    `decode(air_llrs, check, info) -> DecodeOutcome`.
  - `InfoCheck`: the caller's test of a candidate information block (a function pointer and a
    context; nothing allocates).
  - `DecodeOutcome {stop, iterations, half_agreement}`. `stop` is one of:
    - `Accepted`: the check said yes;
    - `Converged`: the decisions stopped moving and the check refused them;
    - `Exhausted`;
    - `NoEnergy`.

## Invariants

- **One check, owned by the caller.** The decoder asks the `InfoCheck` on each iteration's hard decisions
  and stops at the first yes. `wire` passes its CRC check, seeded with the pair's key. A turbo decode
  therefore stops as soon as it is right, and an LDPC decode is accepted only when the frame CRC agrees,
  not merely when the syndrome is zero.
- **Hard decisions on every outcome.** A refused block still comes back. `wire` uses it to read a
  converged block's CRC (the monitor's seed recovery); `rx` uses it as evidence.
- **Deterministic tables.** Every pseudo-random table (turbo interleaver, rate matching, channel
  permutation) comes from integer-only SplitMix64 with fixed domain seeds, never from `<random>`.
  Library shuffles differ between platforms, and two stations must build the same code. Tests pin a
  digest per table.
- **No allocation in `encode` or `decode`.** Tables and workspace are built in the constructor, on the
  control thread, when a configuration changes.
- **No clip and no scale in `fec`.** Both decoders are invariant to a uniform LLR scale. Calibration
  belongs to the demodulator (`phy`).

## Physics relied on

- **Turbo:** a PCCC of two 8-state recursive systematic convolutional encoders, feedback 13 and parity
  15 (octal), each terminated in 3 steps (12 tail bits, never punctured). The interleaver is S-random,
  with spread S >= 0.4 sqrt(K/2).
  - Rate matching selects parity evenly (a Bresenham pattern) and repeats systematic bits first below
    R1/3. A frame-wide channel permutation then spreads every part of the codeword over the frame.
    That permutation is the interleaver against fades and carrier nulls; no other bit interleaver
    exists for data frames.
  - The decoder is max-log-MAP with extrinsic scale 0.75 and 16 iterations. The scale corrects
    max-log's overconfident extrinsic information (J. Vogt and A. Finger, "Improving the max-log-MAP
    turbo decoder", Electronics Letters 36(23), 2000, which finds 0.7 near-optimal). The constant
    lands with that citation and its measurement.
  - Why one long codeword: a frame of 8-16 short codewords fails if any one fails, and each short code
    sits about 2 dB from capacity. One codeword per frame gains about 1-1.5 dB.
- **LDPC:** quasi-cyclic, lifting Z = 27, decoded by normalised min-sum with early stop on a zero
  syndrome.
  - Only the rates a control frame uses exist. Each frame uses one rate:

    | Frame | Content + CRC | Code |
    | --- | --- | --- |
    | Short control frame (every kind but the three below) | 16 + 4 B | 1 x R1/4 |
    | Long control frame (Connect, ConnectAck, Ident), robust | 36 + 4 B | 2 x R1/4 |
    | Long control frame on the fast handshake (16-FSK) | 36 + 4 B | 1 x R1/2 |

    The longest frame sets `kMaxLdpcCodewords` = 2. A rate comes back only with a frame that needs
    it.
  - **R1/2** uses the IEEE 802.11n base matrix (girth 6).
  - **R1/4** has no standard matrix. v2's keeps the 802.11n structure (6 information columns of
    degree 6, the dual-diagonal parity part) with shifts searched for girth 8. Tests prove the girth
    and full rank (k = 162) on the expanded matrix.
  - The matrix v2 ports from had girth 4 despite its comment, and codewords of weight 8. Measured
    with the same normalised min-sum decoder (50 iterations, BPSK/AWGN, 2000 frames per point):

    | Eb/N0 | Factor 0.75, previous | Factor 0.75, girth 8 | Factor 0.9375, previous | Factor 0.9375, girth 8 |
    | --- | --- | --- | --- | --- |
    | 2.0 dB | 36 % | 5.8 % | 60 % | 2.6 % |
    | 3.0 dB | 14 % | 1.2 % | 35 % | 0 % |

    Some of the previous matrix's failures were wrong codewords, which the frame CRC has to catch;
    the girth-8 code produced none.
  - The normalisation factor is one measured constant per rate family, not a retry schedule. Retrying
    a decode at other factors is a recovery hypothesis, owned and measured by `rx`.
- **Several LDPC codewords in one frame** (the robust long frame) are bit-interleaved across each other:
  bit b of codeword c goes to b * Ncw + (c + b) mod Ncw. A fade then hits every codeword a little
  instead of one codeword hard.

## What v2 drops

- The LDPC data frame and the carrier interleaver that served it: one codeword per data frame makes
  them unnecessary.
- The random-graph LDPC fallback for rates without a matrix, and the LDPC rates no frame uses
  (R2/3, R3/4, R5/6).
- The 81-lifting LDPC codes.
- Multi-seed CRC checks, "air posterior" output and seed solving inside the codec. A seed is `wire`'s:
  the hard decisions suffice.

## Tests

`tests/fec/`:

- **Round trips:** every turbo geometry the PHY produces and every LDPC rate, noiseless, decoding in one
  iteration.
- **Pinned table digests** per turbo (K, N), and the R1/4 girth.
- **Error-rate curves vs bounds on BPSK/AWGN**, within standard-error bounds:
  - turbo R1/2 and R3/4 at 8 codewords' length (FER <= 10 % at 2.0 and 3.8 dB Eb/N0; >= 80 % at 0 dB);
  - each LDPC rate against its measured waterfall.
- **Invariances:** decode result unchanged under a uniform LLR scale; `NoEnergy` on all-zero LLRs; the
  all-zero codeword decodes; 20 % erasures still decode at R1/2.
- **Check contract:** the decode stops at the first accepted iteration, and a check that never accepts
  ends in `Converged` or `Exhausted` with the hard decisions filled.

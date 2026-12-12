# fec

## Purpose

Forward error correction for every frame: one turbo codeword per frame, rate-matched to the frame's
exact air-bit count. Control frames and data frames use the same code. A `Codec` encodes an information
block into one frame's air bits and decodes soft air bits back.

`fec` knows no frame types, no CRC and no whitening. Those are `wire`'s.

## Interface

- `fec/llr.hpp`: `Llr` (float, positive = bit 0) and `hardBit`.
- `fec/codec.hpp`:
  - `CodeSpec {info_bits, air_bits}` and `isValid`.
  - `Codec`: built once per session configuration from a valid spec. `encode(info, air)` and
    `decode(air_llrs, check, info, known = {}) -> DecodeOutcome`.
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
  S-random, with spread S >= 0.4 sqrt(K/2).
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

## What v2 drops

- **LDPC entirely:** control frames, data frames, the carrier interleaver that served them, and every
  matrix. One code family serves every frame.
- **Multi-seed CRC checks, "air posterior" output and seed solving inside the codec.** A key is
  `wire`'s: the hard decisions suffice.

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

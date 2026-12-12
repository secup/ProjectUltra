# wire

## Purpose

Every on-air frame format in one place: the content of each frame kind, the information block that
carries it (whitening and CRC), station addressing and the CRC seed, the burst descriptor, the tone
ACK word and the wire version. `wire` does no DSP and chooses no code. It produces and checks the
bytes `fec` encodes.

## Interface

- **`wire/station.hpp`:** `kWireVersion`, `StationHash` (24 bits; 0 and 0xFFFFFF reserved),
  `hashCallsign` and `pairKey(from, to)`.
- **`wire/info_block.hpp`:**
  - `sealInfoBlock(content, key, block)` and `openInfoBlock`;
  - `infoBlockAccepts(block, &key)`, which fits `fec::InfoCheck`;
  - `keyOfBlock`.
- **`wire/frames.hpp`:**
  - `FrameKind`, `RungCode`;
  - the short `ControlFrame` (16 content bytes) and the `LongFrame` (36);
  - `Descriptor` and `DataHeader`;
  - their pack and parse functions;
  - `dataPayloadBytes`.
- **`wire/ack_word.hpp`:** `AckWord`, `encodeAck` (60 coded bits) and `decodeAck`.

## Layouts

Multi-byte fields are big-endian. A frame's content is whitened (a SplitMix64 byte stream with a
fixed seed, the same for every frame), then followed by `CRC-32C(whitened content) XOR key`.

**Short control frame** (16 bytes; with the CRC, 160 of LDPC R1/4's 162 information bits):

| Bytes | Field |
| --- | --- |
| 0 | version (high nibble), 0 (low nibble) |
| 1 | kind |
| 2-3 | seq |
| 4-6 | from |
| 7-9 | to |
| 10-15 | the kind's 6 bytes |

**Long control frame** (36 bytes; 2 x R1/4 or 1 x R1/2 codeword):

| Bytes | Field |
| --- | --- |
| 0-9 | as a short frame |
| 10-19 | the sender's callsign, upper case, NUL-padded |
| 20-35 | the kind's 16 bytes |

**Kind fields:**

- **Connect:**
  - capability bits;
  - forced waveform (or none);
  - forced rung (or none);
  - forced codewords;
  - TX release delay (10 ms units).
- **ConnectAck:**
  - waveform;
  - rung;
  - codewords;
  - the selection SNR (0.25 dB steps, -20..43.75 dB);
  - fading class;
  - TX release delay.
- **ModeChange:** waveform, rung, codewords, SNR, reason.
- **Ack:** the window base seq, then a 32-bit SACK bitmap whose bits 16-17 echo the move epoch.
- **Descriptor:** from = to = `kNoStation`, seq = window anchor (bit 15 present, bits 13-14 move epoch,
  bits 0-12 window base mod 8192). Its 6 bytes: frames, codewords, rung, flags (bit 0: the burst
  carries a full chirp anchor). Its kind, version and stations are fixed, so 64 known bits are
  available for a pinned decode.
- **Ident, Disconnect, TurnOver, TurnRequest, FileCancel and ConnectNak:** kind fields zero.

**Data frame** (one turbo codeword; header 6 bytes, then the payload, then filler to the block's size):

| Bytes | Field |
| --- | --- |
| 0 | flags (bit 0: last frame of the sender's turn; bit 1: window epoch rebase; bits 6-7: move epoch) |
| 1-2 | seq |
| 3 | index (high nibble), count - 1 (low nibble) |
| 4-5 | payload length |

The same header serves the robust and the fast waveform.

**Tone ACK word** (44 bits, LSB-first):

| Bits | Field |
| --- | --- |
| 0-5 | group |
| 6-21 | frame mask |
| 22 | type |
| 23-34 | CRC-12, polynomial 0x80F, initial value seeded with `kWireVersion` |
| 35-39 | rung |
| 40-41 | drive |
| 42-43 | move epoch |

It is coded as four (15, 11) Hamming blocks, 11 bits each.

## Invariants

- **Every CRC is seeded with the pair key.** `pairKey(from, to)` mixes both 24-bit hashes, the
  direction and `kWireVersion` through the SplitMix64 finaliser.
  - A frame of another session, another direction or another version fails like noise (2^-32).
  - The descriptor uses `pairKey(kNoStation, kNoStation)`.
  - No magic bytes exist: the seeded CRC is the frame's identity.
- **The version rides every frame:** in the content of control frames, and in the CRC seed of every
  frame and of the tone ACK.
- **One information-block layout** for every coded frame, and one whitening sequence.
- **A parse rejects any field out of range.** A decoded block that is not a frame of this version is
  dropped, never half-used.
- **`wire` carries a rung only as a `RungCode`.** The catalog that gives it meaning is shared with
  `phy`, `fec` and `rate`.

## Open questions for review

1. **Where does the rung catalog live?** `wire` may depend only on `base`; `rx` and `tx` need the
   catalog, and so does `rate`. Proposal: `base/rung.hpp`, which holds physical parameters only.
2. **PING/PONG:** the spec lists them. v1 removed them because a bare chirp carried no address and
   every idle station answered. The CONNECT opens the call. Proposal: no PING kind.
3. **One data header for both waveforms.** It costs a robust frame 2 bytes against v1's 4-byte header
   (52 -> 50 payload bytes at 3 codewords R1/4). It saves the fast frame 2 bytes (its v1 header CRC is
   redundant under the block CRC).
4. **Meanings v1 overloaded go:** the startup-probe flag on the rung word, and the NACK whose rung 3
   meant "waiting to rebase". They become explicit fields or kinds when `link` needs them.

## Physics relied on

- **CRC-32C** (Castagnoli) has Hamming distance 6 up to 5,243 bits, so it detects every pattern of
  up to 5 errors in any control frame and in data blocks up to that size; beyond it, distance 4 to
  2^31 bits. Its false accept on noise is 2^-32.
- **Hamming (15, 11)** corrects one error per block. The CRC-12 then false-accepts 2^-12 of what the
  blocks miscorrect. The tone ACK's reliability is measured on the modem, never assumed from this.
- **Whitening** gives every frame random-looking content, so no repeated payload builds a peaky OFDM
  symbol.

## Tests

`tests/wire/`:

- **Round trips:** pack, parse and pack again for every kind and field range; rejection of each
  out-of-range field.
- **Pinned vectors:** the whitening stream, the CRC-32C check value, the pair key of known callsigns,
  and one sealed block per frame shape.
- **Seed separation:** a block sealed for (A to B) is refused for (B to A), for another pair, and
  under another version; `keyOfBlock` recovers the key of a sealed block.
- **Tone ACK:** every single-bit error per Hamming block is corrected; two errors in one block are
  caught by the CRC at the expected rate.

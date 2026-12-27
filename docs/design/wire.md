# wire

## Purpose

Every on-air frame format in one place:
- the information block that carries a frame (whitening and CRC);
- station addressing and the CRC seed;
- every control frame kind as typed fields;
- the data frame;
- the tone ACK word;
- the wire version.

`wire` does no DSP and chooses no code. It produces and checks the bytes `fec` encodes. Nothing
outside `wire` reads or writes frame bytes.

## Interface

- **`wire/station.hpp`:** `kWireVersion`, `Callsign` and `makeCallsign`, `StationHash` (24 bits; 0 and
  0xFFFFFF reserved), `hashCallsign`, `pairKey(from, to)`, `publicKey()`, `callsignKey(callsign)`
  and `callPairKey(from, to, callee_key)`.
- **`wire/info_block.hpp`:**
  - `sealInfoBlock(content, key, block)` and `openInfoBlock`;
  - `infoBlockAccepts(block, &key)`, which fits `fec::InfoCheck`;
  - `keyOfBlock`.
- **`base/rung.hpp`:** `RungCode`, the 5-bit index into the rung catalog (used, not defined, here).
- **`wire/control_frame.hpp`:**
  - `ControlFrame {seq, from, to, body}`;
  - `FrameBody`, a variant of one struct per kind: Connect, ConnectAck, Ident, ConnectNak, ModeChange,
    Disconnect, TurnOver, TurnRequest, FileCancel, Descriptor, ShortConnect,
    ShortConnectAck and CallBurst.
  - `controlContentBytes`, `packControl`, `parseControl`.
- **`wire/known_block.hpp`:** `KnownBits {values, mask}`, `knownBlock(content, content_mask, key)`,
  `knownConnectAck(seq, answerer, caller)` and
  `knownShortConnectAck(seq, answerer, caller, callee_key)` (see Known bits).
- **`wire/data_frame.hpp`:** `DataHeader`, `dataKey`, `dataCapacityBytes`, `packData`, `parseData`.
- **`wire/ack_word.hpp`:** `AckWord`, `ackKey(pair_key, call_seq)`, `sealAck(word, key)` (the 7-byte
  block), `ackAccepts` (fec's InfoCheck) and `openAck(block)`.

## Layouts

Multi-byte fields are big-endian. A frame's content is whitened, then followed by
`CRC-32C(whitened content) XOR key`, big-endian.

- **Whitening:** XOR with byte streams of successive `splitmix64Next` outputs, each giving 8 bytes,
  least significant first. The content's first 9 bytes (its head: a control frame's kind, seq
  and both stations; a data frame's flags, seq and first 6 payload bytes) take the stream from
  the seed 0x57484954454E3031 ("WHITEN01"). The rest takes a stream keyed by the head's plain
  bytes: from that seed, for each 8 head bytes (big-endian, the last word shorter), the seed
  becomes the `splitmix64Next` output of seed XOR word. The tone ACK's 4 content bytes take the
  fixed stream alone.
- **CRC-32C:** Castagnoli, reflected (polynomial 0x82F63B78), initial and final value
  0xFFFFFFFF; "123456789" gives 0xE3069283.
- **Callsign:** a base of 3-11 characters of A-Z, 0-9 and '/', and an SSID 0-15 ("K1ABC-10";
  0 is written without a suffix). On the air, 10 bytes: 6 bits per character (0 padding, 1-26
  A-Z, 27-36 0-9, 37 '/'), then the SSID's 4 bits, then zeros.
- **Station hash:** FNV-1a (64-bit) over the base's 11 characters, NUL padding included, then the
  SSID byte, then one `splitmix64Next` with that as its state; the top 24 bits. 0 becomes 1 and 0xFFFFFF
  becomes 0xFFFFFE, so neither reserved value occurs.
- **Pair key:** the low 32 bits of `splitmix64Next` with the state
  `version << 48 | from << 24 | to`.
- **The public key** seals the Ident. It is the pair key of the reserved no-station on
  both ends, `pairKey(0, 0)` (0xBAE97223 at version 3, 0x79B18EC1 at version 2).

The tests pin these against an independent implementation.

**Control frames.** Short frames carry 16 content bytes and a CRC in a 160-bit block.
Connect, ConnectAck and Ident carry 36 content bytes and a CRC in a 320-bit block.
On spread, Disconnect uses 672 air bits and the full call uses 1344 per long frame.
The OFDM descriptor keeps its 648 air bits. The short call has separate codes.

| Bytes | Field |
| --- | --- |
| 0 | kind (the variant index) |
| 1-2 | seq |
| 3-5 | from |
| 6-8 | to |
| 9-15 | short frame: the kind's fields |
| 9-18 | long frame: the callsign, packed (6 bits per character, then the SSID) |
| 19-35 | long frame: the kind's fields |

Kind fields, in order, one byte each unless noted:

- **Connect** carries a waveform mask, forced rung, forced codewords, deaf-after and
  `payload_bytes` (bytes 23–24). Both request kinds offer every rung with
  `catalogWaveformMask(band)`. Bit w means the caller receives `Waveform` w.
  `validWaveformMask` rejects bit 0 and any bit beyond the last waveform. Deaf-after is
  the delay from the end of the sender's frames until it hears again, rounded up in 10 ms steps.
- **ConnectAck:** rung, codewords, selection SNR ((dB + 20) x 4), channel verdict, deaf-after,
  `continue_at` (3 bytes; 0 but in answer to a Connect that goes on, link.md, Resume).
- **Ident:** the peer's callsign, packed as the sender's (bytes 19-28): "<station> TO <peer>". It
  must hash to `to`, a station other than the sender. All zero when the sender has not heard its
  peer's callsign (a short call's callee before the caller's Ident; one that never heard frame 3
  sends it to every station).
- **ConnectNak:** reason.
- **ModeChange:** rung, codewords, SNR, reason.
- **Descriptor:** frames, codewords, rung, flags (bit 0: full anchor), window base and move epoch
  (2: bits 0-12, 13-14).
- **TurnOver:** the word (0 Grant, 1 Empty), turn (2, from 1), attempt (from 1), rung, deaf-after.
  Only between two distinct stations, at a rung of the catalog.
- **Disconnect, TurnRequest and FileCancel:** none.

Both requests carry `payload_bytes` as a big-endian unsigned 16-bit count of the caller's
compressed stream bytes, including item headers. Zero means unknown. `announcedPayloadBytes`
saturates at 65,535 before narrowing. The count informs the first rung choice (link.md, The
first rung). A larger stream still travels in full. Byte 25 of a Connect is 1 when the
stream begins with the caller's callsign item, as it does after a first burst (CallBurst below)
that was never answered, and 2 when it goes on with an interrupted one (link.md, Resume): then
bytes 26–28 are `start`, 29–31 `held` and 32–35 `crc`, big-endian, and a `start` not below `held` is
refused. They are zero otherwise.

**Short call.** These two kinds use the nine-byte header, whitening and directional
pair key above. They require distinct unicast stations. Neither is a first contact.

| Byte | ShortConnect (kind 10) | ShortConnectAck (kind 11) |
| --- | --- | --- |
| 9 | Waveform mask, bit zero reserved | DATA rung from the catalog (bits 0-4), zero (bits 5-6), first DATA anchor Short (bit 7) |
| 10 | Forced rung | Codewords |
| 11 | Forced codewords | Selection SNR |
| 12 | Caller deaf time | Channel verdict |
| 13 | Code for the reply (bits 0-3), zero (bits 4-6), reply chirp Short (bit 7) | Answerer deaf time, all eight bits |
| 14–15 | `payload_bytes` | Zero |

The request uses the answer signature's choice. Its own `ControlCode` selects the
reply. Only labels 1 and 2 are assigned, for 224 and 336 air bits.
They are independent of the DATA rung. The response must name a real rung.
Field encodings follow Connect and ConnectAck. `deafAfterClass` rounds the byte
of 10 ms ticks up to the next multiple of 17 ticks, then divides by 17.
Zero stays zero. The fifteen other classes cover the remaining 255 values.

**A call's first burst (kind 12, CallBurst).** On a strong link the answer signature names a rung
cap in its code's place (`kFirstBurstCaps`: rungs 4, 5, 6, 8 and 10, choices 3 to 7; frame 3's code
is then `kDecliningCode`), and the caller sends DATA at once (session.md, A short call). The burst's
descriptor block then carries this kind: the caller's address and the call's seq, which the callee
cannot know, and what frame 3 and a descriptor would have said.

| Byte | CallBurst |
| --- | --- |
| 9 | Members, 1 to 16 |
| 10 | OFDM DATA rung |
| 11 | Caller deaf time |
| 12-13 | `payload_bytes` |
| 14-15 | Zero |

It is sealed as a call request, with `callPairKey` under the callee's key, so a twin of the callee's
hash opens nothing. `openCallBurst` checks one block with no search: the sender it claims gives the
key. The window base and the move epoch are 0, since it opens the stream, and the burst has its
anchor.

Unused bytes are zero, and a parse rejects any that aren't. Data acknowledgements are the tone
ACK's; a control frame that needs acknowledging gets its kind with the `link` flow that needs it.

A parse also rejects:
- a sender of 0 or 0xFFFFFF, or a destination of 0. Both short-call kinds also reject a
  broadcast destination or a self-addressed frame.
- a long frame whose callsign does not hash to its sender: the callsign is always the sender's;
- a short kind in a long frame and the reverse.

A SNR beyond the -20..43.75 dB scale is sent as its end. Deaf-after is held in ms, 0..2550, and
rounded up to 10 ms when packed.

**A ConnectAck carries its Connect's seq.** A caller accepts only the answer to its current call,
so a late answer to an earlier call cannot open a session. A retry repeats its call's frame
exactly, including seq and `payload_bytes`, so a receiver can combine the copies. A new call
takes a new seq.

**A call is sealed to the called callsign.** A frame names its stations by hash, and 24 bits do
not name a station: N15TJZU hashes to W1AW's 0xEFFAA8. An addressed control frame other than
the public Ident is sealed with
`callPairKey(from, to, callee_key)`: the pair key mixed (SplitMix64 of pair key << 32 | callee
key, the low 32 bits) with the called station's `callsignKey`, a 32-bit key of its full callsign
from the same FNV state as the hash under its own tag (SplitMix64 of FNV XOR "CALLEEKY", the low
32 bits), so it is independent of the hash: a twin shares it at odds 2^-32. A call request
(Connect, ShortConnect) is sealed to the station it calls. Other private controls, DATA and ACKs
use the call's callee. Both ends hold the key from the first frame: the caller typed
the callsign, and the callee is that station. A twin fails every check of the call as noise does,
and a station of an earlier build, which seals with the pair key alone, fails at the Connect.
`pairKey` alone still seals the OFDM descriptor: a twin may read one, and every frame then fails.

**An Ident is public.** Any listener can open it with `publicKey()`. The sender's callsign
must hash to `from`. Once the sender knows the peer's callsign it includes that name too,
and it must hash to `to`. A short callee that never heard frame 3 has no peer address and
identifies to every station. The CRC alone binds neither address. The live session checks
both addresses, the sequence and the known callsigns. A public Ident for another station
cannot identify the caller to this session.
Independent sealed vectors in `tests/wire/ident_vector.hpp` pin both names and the public
CRC. Session checks the same vectors against a live short call with the same sequence.

**First contact.** A station that is in no session knows no peer, so it cannot seed the check with a
pair key. `firstContactAccepts` (an InfoCheck whose context is a `CalledStation`: the station's own
hash and callsign key) takes the sender from the candidate's bytes 3-5 and checks the CRC with
`callPairKey(sender, me, my callsign key)`. That is not circular: the key covers both hashes and
this station's callsign, so a block sealed for any other pair, direction or callsign fails like
noise, and the check further requires a Connect whose `to` is this station and whose callsign
hashes to its sender. One candidate fixes its sender, so exactly one CRC value passes: on noise
the false accept stays 2^-32 per check.

What the check does not establish: freshness. A retry, or an old call to this station, passes again
(retries must). The key holds no nonce; `session` owns duplicates and freshness (the seq rule).

**The descriptor** is an ordinary short frame, seeded with the session's pair key like every other.
Its receiver already knows bytes 0-8 (kind, both stations; seq is 0), and those 72 bits are
pinned in a weak decode, so a parse refuses a descriptor whose seq is not 0. A frame of another
session fails the check like noise, unless its pair of stations has the same two hashes. A monitor
learns the stations from the Connect, or recovers the key with `keyOfBlock`.

**Known bits.** A station often knows much of the next block before decoding it, and a decoder
that pins those bits gains margin. `KnownBits` is laid out as the sealed block fec decodes - the
whitened content, then the CRC, bit i at `(byte[i / 8] >> (7 - i % 8)) & 1` - with `mask` 1 where
known and `values` 0 where not. With the head known, whitening XORs a known stream, so each known
content bit stays a known block bit; a mask must cover the head. **The CRC is never known**,
even when every content bit is: it is the decode's own check, and a decoder pinning a whole block
could only return the template, accepted on any waveform with any evidence.
- **The answer to a call** (`knownConnectAck`): its kind, seq, both stations, the answerer's
  callsign and the zero padding, 31 of the 36 content bytes, **248 bits**. The five fields (rung,
  codewords, SNR, verdict, deaf-after) and so the CRC are not. `continue_at` is part of that
  padding: only a caller whose Connect goes on with nothing knows it. Tests seal 2000 answers with random
  fields and check every known bit, and check that another seq, answerer or destination breaks
  them.
- **The short answer** (`knownShortConnectAck`). The caller knows the kind, sequence and both
  addresses, so it can predict the whitened padding too. Bytes 0–8 and 14–15 give **88 bits**.
  Bytes 9–13 and the CRC stay free. Sequence zero is valid. Equal or non-unicast addresses
  give no hint. Tests compare the mask with independently sealed answers and vary all five fields.
- **Call requests.** For both Connect and ShortConnect only the kind and destination are
  known on first reception (32 bits). The body whitening and the payload size are unknown.
- **A Connect retry** repeats the first: every content bit (`knownBlock` with a full mask), the
  CRC left to the decode.

**Data frame** (one turbo codeword):

| Bytes | Field |
| --- | --- |
| 0 | bits 0-4 the seq's distance from its epoch's first (31: further than 30), bit 5 partial, bits 6-7 move epoch |
| 1-2 | seq |
| 3-5 | offset: the payload's first byte in the stream (M5 S2, below) |
| 6.. | payload |

A partial frame's payload ends with 0x80 and zeros: its last
nonzero byte is the mark. A frame of 60 information bytes carries 50 payload bytes. A frame whose
interval (offset plus payload length) passes 2^24 is refused; `sendFile` refuses a file whose
stream (8 header bytes and the file) would.

Nothing in the header depends on the frame's slot in its burst: no index, count or turn flag (they
were in the first layout, #118). A frame repeated in a later slot or burst is bit-identical, so
the receiver soft-combines its copies (docs/design/link.md, W slots); every robust burst has W
slots, so the receiver knows the count and the turn's end from the rung.

Its block is sealed with the call's key, not the pair's: `dataKey(callPairKey(the frame's sender,
its receiver, the callee's callsign key), the call's seq)` = `callKey(that key, seq, 0x444B "DK")`, so a frame of an earlier call
between the same stations fails like noise when the seqs differ (the seq stream's terms: Tone ACK
block). `callKey(pair, seq, domain)` is SplitMix64 of domain << 48 | pair key << 16 | seq, the low
32 bits; the ACK's is the same mixing under 0x414B "AK".

**Tone ACK block** (7 bytes: 56 information bits). Its content is a 32-bit word, LSB-first, stored
big-endian and whitened like every block's content:

| Bits | Field |
| --- | --- |
| 0-5 | group: the low 6 bits of the receiver's next expected seq |
| 6 | next anchor Short: the frame mask's bit 0, which no held frame sets (Chirp length requests) |
| 7-21 | frame mask bits 1-15: bit i, it holds seq next + i |
| 22 | type |
| 23-26 | rung (`kAckRungBits`; every catalog code fits, asserted at compile time) |
| 27 | anchor optional: the receiver can find the next burst without its anchor (link.md, The anchor) |
| 28-29 | drive |
| 30-31 | move epoch |

Then `CRC-24(whitened content) XOR (key & 0xFFFFFF)`, big-endian: CRC-24 with polynomial 0x864CFB,
initial value 0xB704CE, not reflected, no final XOR ("123456789" gives 0x21CF02). `key` is the call's
`ackKey(callPairKey(the ACK's sender, the burst's sender, the callee's callsign key), the call's
seq)`: SplitMix64 of
0x414B ("AK") << 48 | pair key << 16 | seq, the low 32 bits. Two calls between the same stations
share a pair key, and the word's group and epoch restart with a call, so the pair key alone would
accept an earlier call's ACK outright. The call's seq (its Connect's, echoed by the ConnectAck)
makes it fail like noise, 2^-24 per check, whenever the two calls' seqs differ. A seq that recurs
gives back the same key, so this rests on session's seq stream: drawn from the run's seed, never
the station's previous call's seq, an earlier one with chance 2^-16 per call; across runs only as
far as the seed differs, so a real station seeds from its clock (a simulated run replays its seqs
exactly). An earlier call's ACK also reaches a window only from a peer still in that call: ending a
call on both sides is session's. fec's turbo code carries the block (56 -> 240),
phy's ACK tones carry the coded bits. A CRC-valid word naming a rung the catalog does not hold is
refused.

Why 24 bits: the ACK window has no sync threshold (rx's AckReceiver decodes the window's best
timing), so on a busy frequency another station's 16-FSK reaches the decoder every turn and the CRC
alone guards it. Up to 16 decoder iterations each test the check: 16 x 2^-24 = 9.5e-7 per turn,
under the 1e-5 asked of it; CRC-16 would give 2.4e-4 (rx.md measures the sync and the per-try
pass rate).

### Chirp length requests (version 3; session names frames 3 and 4 and the first DATA anchor)

The station that will receive a frame names the length of its chirp (`sync::ChirpLength`, sync.md
Short chirps), as it already names the frame's code or rung: its own reading of that sender, on
the path the frame takes, decides (rate's verdict on the reading and its age). One bit per naming
site, each in a field that every version-2 parser refuses when set, so a receiver from before the
bump fails closed. The bump to `kWireVersion` 3 changes every pair key, the public key with them.

| Site | Bit | Names the chirp of |
| --- | --- | --- |
| Answer signature | the `ControlCode` nibble's bit 3 (its codes are 1 and 2) | frame 3, the ShortConnect |
| ShortConnect | byte 13 bit 7 (the reply code's high bits) | frame 4, the ShortConnectAck |
| ShortConnectAck | byte 9 bit 7 (the rung takes bits 0-4; bits 5 and 6 stay refused) | the first DATA burst's anchor |
| Tone ACK | word bit 6, the frame mask's bit 0 | the next burst's anchor |

- **A request, never a promise.** A sender on its retry, timeout or RTO path sends the Full chirp
  whatever was named (session.md), and a receiver keeps its Full detector running in every window:
  only the Short detector is limited to windows its own station named Short.
- **The tone ACK's mask.** Bit 0 meant "holds seq next", false by definition (next is the first seq
  not held), so link refused it and it never reached the air. The mask now covers next + 1 ..
  next + 15 in bits 1-15: a window of at most 16 frames, `link::kMaxWindow`, defined as
  `wire::kAckMaskBits`. `anchor_optional` (bit 27) keeps its meaning; the bit names the anchor's
  length only when an anchor is sent.
- **The frame 2 chirp** stays Full in this slice: the call signature has no sent spare bit (its
  last nibble is unsent, RS(14, 7)), and naming it needs a per-peer reading store first. Then it
  takes the signature's 8th symbol (a joint change with fec and the detector's report lag), never a
  coarser deaf-after class.
- **Known bits.** The short answer's flag shares byte 9, which `knownShortConnectAck` already leaves
  free: its 88 known bits stand, and bytes 14-15 stay padding, kept for the answerer's
  `payload_bytes` at M7 (link.md, The budget; Codex: a flag there would alias a 256-byte count).

## OFDM data frames and the descriptor (M5, agreed with Mac 2026-12-13; measurements pending)

**Data header.** An OFDM rung change or a crossing re-cuts only the unacknowledged bytes
(docs/design/link.md, OFDM bursts), so a frame is placed by its stream offset, not by its seq:

| Bytes | Field |
| --- | --- |
| 0 | as the robust frame (distance, partial, move epoch) |
| 1-2 | seq (the ACK's) |
| 3-5 | offset: the payload's first byte in the stream |
| 6.. | payload: one contiguous interval from the offset |

24 bits bound a transfer at 16 MiB (7.5 hours at 5 kbps). Cost: 3 bytes of 162 at QPSK R1/4
(1.9 %), of 1458 at 64QAM R3/4 (0.2 %). The robust frames carry it too (Mac, 2026-12-13): one
reassembler, and a crossing down loses nothing, at 3 of 60 bytes (5 % at the floor). An implicit
offset (the epoch's start plus seq times 53, the start in the epoch's first frame) was refused:
that frame lost would misplace every byte after it. If the floor's cost measures
large, the field shrinks (an offset relative to the window base) rather than going implicit.

A frame is one interval, offset to offset plus its payload's length: a re-cut never packs two
holes into one payload (Codex: holes [0, 152) and [304, 456) packed at offset 0 would overwrite
the held [152, 304)). Any frame whose interval is shorter than its capacity is `partial`, with
the pad marker as now, interior frames too; the end of the file stays the declared length and
its CRC.

**The descriptor** keeps its fields and its place (Layouts: an ordinary short frame under the
pair key), with two changes:
- **Codewords are derived.** With one cell count per geometry (phy.md), a frame's air bits follow
  from the geometry and the rung; the byte must equal them, and a parse refuses one that does not
  (in Connect, ConnectAck and ModeChange too). It stays on the wire until a version change frees
  it.
- **Frames is `W`**: every burst fills its slots (link.md), so the field is checked, not read.
- **The window base is the first seq of the sender's newest epoch** (link.md, Abandoned seqs),
  not its ARQ base: the receiver abandons every seq below it.

**Known bits, in layers.** Each layer is one more decode of the same 648 soft bits, each tried
only if the one before fails:
1. The head, 72 bits (as now), and the structural zeros: byte 15 (unused, 8), flags bits 1-7 (7),
   the top 3 bits of frames (16 needs 5) and of rung (31 needs 5), bit 15 of the base word (1):
   94 bits, true of every descriptor.
2. Per rung hypothesis: the sender's rung is the current one, the commanded one, or (after two
   unheard windows) one below: frames and codewords follow from the rung; full anchor from
   whether rx found a chirp before it. The move epoch is left free: the descriptor is how a
   receiver learns a new one, and a pinned epoch would exclude exactly the descriptor that
   carries the change (Codex, on ee799250). 113 of the 128 content bits, leaving the 13-bit
   window base, the 2-bit epoch and the CRC: at most 3 decodes. Acceptance, before the layer is
   adopted (not yet built or measured): every masked bit agrees with sealed descriptors at every
   legal move epoch, both epoch bits left free, across the allowed epoch changes (a lost
   command, two lost descriptors, the 3 -> 0 wrap); recovery under the right rung after layer 1
   fails, measured apart from wrong accepts. Today's tests cover the 72-bit head alone
   (tests/wire/test_known_block.cpp, tests/fec/test_codec_fer.cpp).
v1 pinned 82 (its head and two pad bits) on a single retry. fec.md measured the 72-bit head at
0.5 dB: 26 failures in 400 against 159. Before either layer is built, measure (fec.md's method):
the descriptor's FER against SNR with the head alone, layer 1 and layer 2, and the wrong-accept
rate under wrong rung hypotheses.

**Wrong accepts.** A wrong hypothesis pins bits the real block does not have, so the decoder
returns a block that differs from the sender's; it passes only if that block's CRC-32C, seeded
with the pair key, happens to hold: 2^-32 per check, as on noise. A candidate gets at most 4
decodes (layer 1, then 3 hypotheses), each up to 16 iteration checks (fec's early stop, as the
ACK's count): 64 x 2^-32 = 1.5e-8 per candidate, a factor of 671 under link's 1e-5 per turn for
one candidate a turn (one found anchor a burst while the anchor heads every burst). This is
conditional: it holds if a wrong decode's CRC residual is uniform, which a wrong template alone
does not prove (the same pair key and head, and neighbouring descriptors share most air bits:
window base 5000 and 5001 share 508 of 648). Measured before layer 2 is built: valid
transmissions decoded under wrong rung, epoch, anchor and neighbouring-base templates, every
early-stop iteration counted, turns counted and a confidence limit reported (zero in 400 turns
bounds the rate only at 0.75 %, far above 1e-5, so the count must be large or the bound argued).
With chirpless bursts the candidate rate becomes the structure detector's false-candidate rate
on noise and QRM (Mac), and the margin is derived again from it.
The window base is not pinned: it is the first seq of the sender's newest epoch, constant
through an epoch and so far behind the receiver's next in a long one, and it jumps forward at a
re-cut; only a descriptor of a new epoch has its base read (link.md, Abandoned seqs).

**Deferred to chirpless bursts (Mac): a member found without the burst's start.** While the
anchor heads every burst, a lost anchor means no burst is found at all, so this arises only once
the chirpless detector exists; P(descriptor and anchor lost | a member decoded) is measured on the
M5 gate then, and decides between the options below. Without the descriptor and the
anchor, a decoded member does not tell its slot (no index in the header: copies must stay
bit-identical), so the receiver cannot place the burst's end and sends no ACK; the sender's missing
ACK path resends. On fading a fade covering only the descriptor's 0.21 s may be common. Two ways to
carry the index outside the codeword, so copies still combine:
- the member's pilots drawn on (slot, symbol, carrier): the structure detector tests `W`
  hypotheses (its CPU and its false detections times `W`);
- the LTS pair's sign pattern: 2 bits, too few for 14 slots.
Or none, if the measured P(descriptor and anchor lost | a member decoded) is small on Good and
Moderate. rx's and phy's to choose.

## Invariants

- **Every CRC seed depends on the wire version.** `pairKey(from, to)` mixes both hashes, the
  direction and `kWireVersion` through SplitMix64. The descriptor uses that pair key directly.
  Private controls bind it to the called callsign. DATA and ACKs further mix in the call's
  sequence and their own domain. An Ident uses the version's public key.
- **Wire version 3** adds the chirp length requests (Chirp length requests, above) to version 2's
  M5 size announcement and stream format. Each format change takes a new version (link.md,
  Versions). Both stations must agree even when the content
  bytes have the same meaning. The CRC checks reject another version like noise, with false
  acceptance probability 2^-32 for frames and 2^-24 for the tone ACK. The short signatures
  carry no CRC, so the version check follows on ShortConnect. Independent vectors in
  `tests/wire/whitening_reference.py` pin the current version and the one before it for the
  refusal tests.
- **One information-block layout** for every coded frame, and one whitening rule.
- **Distinct frames are far apart on the air.** Whitening, the CRC and the code are linear, so
  under one fixed stream two frames of equal payload differing in a few bits (seqs a and a+1, a
  Connect and the next call's, two callers' Connects) shared 70-85 % of their air bits (Mac,
  through the real packer, seal and code), past the 0.747 rx's copy test takes for a copy. With
  the body keyed by the head they share about half: Codex computed the coded agreement through
  the turbo code for seqs 0/1, 63/64, 255/256 and 16383/16384, 690-800 of 960 air bits before
  and 503-527 after (994-1,056 of 1,920), and a Connect's seq 0x0102/0x0103, 942 to 726 of
  1,296. A copy is still bit-identical. The head's own bits keep their old relation; the body's
  independence is pseudo-random (72 head bits map to a 64-bit seed), not a guarantee. The key is
  the head, not the CRC: a known head keeps the stream known, and a CRC is never known.
  - **The gap:** two frames with the same head and different bodies share one body stream, so
    their air bits keep the old linear relation. Within a call's live window a seq is one frame:
    a retry is the identical frame, and a resent data seq carries the same payload. The 16-bit
    seq wraps in a long call (65,536 frames, about 3.4 MB), so rx must hold no reception of a seq
    a whole wrap old. Across calls the same pair of
    stations restarts its seqs, but the data key (`dataKey`, by the call's seq) differs, and rx
    holds each call's receptions under its own session epoch, so they never meet in its copy test.
    One case to watch: every answer to one call is today the same ConnectAck (`queueAck`), but
    once each answer carries the SNR and rung read from the Connect copy it answers, two answers
    to one call share a head with different bodies. Before that lands, rx's release rule must hold
    for them (a join stays tentative; the CRC judges), or the varying fields move into the head
    (which would cost the ConnectAck's known body). Descriptors already have the property: a
    window base 5000 and 5001 share 508 of 648 air bits (Codex), so rx must join descriptors only
    within the group it expects (M5).
- **Typed fields only.** `link` and `session` build and read structs; `wire` packs them and
  range-checks them. A parse rejects any field out of range and any nonzero unused byte.
- **`wire` carries a rung only as a `RungCode`.** The catalog that gives it meaning is `base`'s.
  A parse accepts any code 0-31 and any codeword count; whether a session can use them (a code the
  catalog holds, a nonzero count) is for `rate` and `link` to judge before sizing anything.
- **No meaning is overloaded.** Every flag and field means one thing.

## Physics relied on

- **CRC-32C** (Castagnoli) has Hamming distance 6 up to 5,243 bits, so it detects every pattern of
  up to 5 errors in any control frame and in data blocks up to that size; beyond it, distance 4 to
  2^31 bits. Its false accept on noise is 2^-32 per check if the CRC field is uniform given the
  body; successive iterations' decisions are correlated, so over M checks the union bound M x 2^-32
  holds without assuming independence. Every turbo iteration of every shape and every recovery
  decode is a check: about 1e-7 per foreign chirp at worst. These are bounds, not measurements.
- **The tone ACK's CRC-24** detects every single-bit error and every burst up to 24 bits in its
  56. Its false accept on noise is 2^-24 per check under the same uniformity assumption, M x 2^-24
  over M checks; rx measured the noise-only pass rate per check at 6.3-7.1 x 2^-b for small b,
  growing with the iteration count, so the cap of 16 bounds it. The ACK's reliability is measured
  on the modem, never assumed from this.
- **Whitening** gives every frame random-looking content, so no repeated payload builds a peaky
  OFDM symbol.

## Tests

`tests/wire/`:

- **Round trips:** pack, parse and pack again for every kind and field range; rejection of each
  out-of-range field, of nonzero unused bytes, and of malformed padding.
- **Pinned vectors:** the whitening streams, the CRC-32C check value, the pair key of known
  callsigns, and one sealed block per frame shape, from an independent Python implementation
  (`tests/wire/whitening_reference.py`, which first reproduces the fixed-stream vectors), two of
  them also derived independently by Codex. Round trips at every length around the head (1, 4, 8,
  9, 10, 17, 18 bytes).
- **Known heads:** a descriptor's 72 head bits hold for every body; a mask with a head bit unknown
  leaves the body unknown.
- **Distinct heads, independent bodies:** equal payloads under seqs 0/1, 63/64, 255/256 and
  16383/16384, and under two `from` hashes, seal to bodies about half apart; a copy, identical.
- **Seed separation:** a block sealed for (A to B) is refused for (B to A), for another pair, and
  under another version; the same holds for the ACK word; `keyOfBlock` recovers the key of a sealed
  block.
- **Tone ACK:** the CRC-24 check value and pinned blocks; every field at its extremes; the other
  direction, other pairs and an earlier call between the same stations refused; every single-bit
  error refused. Its decoding and error rates are fec's and phy's to measure (phy.md, rx.md).

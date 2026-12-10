# ULTRA Protocol v2 (Implementation-Aligned Spec)

Status: aligned with `main` as of 2026-02-12; frame types, flags, handshake, ARQ windows, disconnect
and forced profiles re-checked against the code 2026-12-05 (code references by function / class name:
the connection policy header is being split into themed headers, so its line numbers move).

## Scope

This document describes how ULTRA v2 currently behaves in code, not historical intent.

Primary sources:
- `src/protocol/frame_v2.hpp`
- `src/protocol/frame_v2.cpp`
- `src/protocol/connection.hpp`
- `src/protocol/connection.cpp`
- `src/protocol/connection_handlers.cpp`
- `src/protocol/connection_arq.cpp`, `connection_session.cpp`, `connection_data.cpp`
- the `connection_policy` namespace (`src/protocol/connection_policy.hpp`, being split into themed headers)
- `src/protocol/selective_repeat_arq.hpp`
- `src/protocol/selective_repeat_arq.cpp`
- `src/protocol/waveform_selection.hpp`
- `src/protocol/ofdm_data_frame.hpp`, `src/protocol/mcdpsk_frame.hpp` (the compact DATA layouts)
- `src/protocol/descriptor_window_anchor.hpp`
- `src/protocol/file_transfer.hpp`
- `src/protocol/file_transfer.cpp`
- `src/protocol/compression.hpp`
- `src/protocol/compression.cpp`

## Key Constants

- v2 magic: `0x554C` (`"UL"`)
- Ping/Pong raw marker: `"ULTR"` (4 bytes)
- Control frame size: 20 bytes
- Data frame header: 17 bytes
- Data frame CRC trailer: 2 bytes
- LDPC coded block: 648 bits (81 coded bytes)
- Callsign sanitization length: 8 chars (`sanitizeCallsign`)
- Connect payload callsign field: 10 bytes, the sender's only (null-terminated; the destination is `DST_HASH`)

## Waveform Modes and Capabilities

`WaveformMode` values:
- `0x00` reserved (formerly `OFDM_COX`, the Schmidl-Cox mode; removed, never reuse)
- `0x01` `OTFS_EQ` (reserved; not advertised by production builds)
- `0x02` `OTFS_RAW` (reserved; not advertised by production builds)
- `0x03` `MFSK` (reserved; not implemented)
- `0x04` `MC_DPSK`
- `0x05` `OFDM_CHIRP`
- `0x06` `OFDM_NARROW`
- `0xFF` `AUTO`

`ModeCapabilities` bitmap:
- `0x01` reserved (formerly the `OFDM_COX` bit)
- `0x02` `OTFS_EQ` (reserved; not in `ALL`)
- `0x04` `OTFS_RAW` (reserved; not in `ALL`)
- `0x08` `MFSK` (reserved; not in `ALL`)
- `0x10` `MC_DPSK`
- `0x20` `OFDM_CHIRP`
- `0x40` `OFDM_NARROW`
- `0x80` `PHY_MASK_V1` (optional per-frame PHY carrier-mask header; on CONNECT_ACK it rides bit 7
  of `cw_count` instead, since that frame's capability byte carries the fading index)
- `0x70` `ALL` production-supported modes (`MC_DPSK | OFDM_CHIRP | OFDM_NARROW`)

## Frame Families

There are 4 practical families on air.

1. Raw Ping/Pong (no LDPC frame container)
2. ControlFrame (20 bytes)
3. ConnectFrame (serialized as Data-style frame, 34 bytes)
4. DataFrame (variable serialized size; inside a session it goes on the air in a compact layout,
   below)

### Raw Ping/Pong

- On air: the MC-DPSK dual chirp + 8 training symbols + 1 reference symbol (`encodePing` =
  `generatePreamble`), no data, no LDPC, no addressing (66 816 samples, 1.39 s). A PONG is the
  same waveform. The `PingFrame` "ULTR" struct is not sent; it survives only in tools and tests.
- Meaning comes from local state: a bare chirp received while DISCONNECTED is a PING (answer
  with a PONG); while PROBING it is the PONG (send the CONNECT).
- The receiver classifies it by the silence after the training symbols (PATH1, data/training RMS
  over the next 5 000 samples) and, at low SNR, by a solid chirp lock with no decodable payload
  (PATH2). Since 2026-11-10 PATH1 is judged as soon as those 14 216 samples have arrived, not
  after a whole one-codeword slot (INV-HANDSHAKE-002).

### ControlFrame (20 bytes)

Layout:
- `MAGIC(2) TYPE(1) FLAGS(1) SEQ(2) SRC_HASH(3) DST_HASH(3) PAYLOAD(6) CRC16(2)`

Used by frame types where `v2::isControlFrame(type)` is true:
- `PROBE`, `PROBE_ACK`, `KEEPALIVE`, `MODE_CHANGE`, `ACK`, `NACK`, `TURNOVER`, `TURN_REQUEST`,
  `FILE_CANCEL`, `DISCONNECT`, `BURST_HEADER`, `BEACON`

### DataFrame (variable)

Layout:
- `MAGIC(2) TYPE(1) FLAGS(1) SEQ(2) SRC_HASH(3) DST_HASH(3) TOTAL_CW(1) LEN(2) HCRC(2) PAYLOAD(LEN) FCRC(2)`

### ConnectFrame (34 bytes serialized)

ConnectFrame uses DataFrame-style header + fixed payload (INV-HANDSHAKE-001):
- Header: 17 bytes (`TOTAL_CW` = `kConnectFrameCodewords` = 2, `LEN` = 15)
- Payload: 15 bytes (`ConnectFrame::PAYLOAD_SIZE`; 17 with a 10-byte ASCII callsign until 2026-12-10)
- Frame CRC: 2 bytes
- Total serialized bytes: 34 (36 until the call64 callsign, 2026-12-10 - WIRE BREAK; 35 until the transmit-release
  byte, 2026-11-30), 6 spare in the 40 the frame holds, sent over MC-DPSK as
  a fixed 2-codeword R1/4 frame with frame-level interleaving (4.8 s of DBPSK airtime; 45 bytes in
  4 codewords, 8.3 s, before 2026-11-10). The same bytes also go as ONE R1/2 codeword
  (`kHandshakeMfskRate`, `kHandshakeMfskCodewords`, `gui/modem/handshake_mfsk.hpp`): over 16-FSK
  for a CONNECT retry and the answer to an M-FSK CONNECT, and over DBPSK for the fast first CONNECT
  when the PONG read >= 6 dB (INV-HANDSHAKE-FAST-001). The receiver tries the span every way.

Payload fields:
- `SRC_CALL[8]` — the SENDER's callsign, call64 (see Callsigns below; station identification: CONNECT
  carries the initiator's, CONNECT_ACK the responder's), all zero for none. The destination is
  `DST_HASH` only. Until 2026-12-10: 10 bytes of ASCII, every callsign cut to 8 characters.
- `mode_capabilities[1]` (CONNECT_ACK: the responder's fading index)
- `negotiated_mode[1]`
- `initial_modulation[1]`
- `initial_code_rate[1]`
- `measured_snr[1]` (CONNECT_ACK)
- `cw_count[1]` (bits 0-3 CW count, 4-6 ladder rung on CONNECT_ACK, 7 PHY_MASK_V1 on CONNECT_ACK).
  On CONNECT, 0 = AUTO: this code always sends 0 (the initiator-side `ConnectionConfig::forced_cw_count`
  had no writer and was deleted 2026-12-05) and the responder honours a nonzero value; the
  forced-frame-size knob `ULTRA_FRAME_CW` sets the CW count at both ends instead.
- `tx_release_10ms[1]` — the sender's transmit release (VOX delay or PTT tail + T/R) in 10 ms units:
  the peer waits this long after the sender's audio before answering (INV-TX-RELEASE-001)

Used for:
- `CONNECT`, `CONNECT_ACK`, `CONNECT_NAK`. DISCONNECT is a 20-byte ControlFrame: the 36-byte
  `ConnectFrame::makeDisconnect` and the OFDM encoder's ConnectFrame `total_cw` patch were deleted
  2026-12-04, and the receive side of that form (`Connection::handleDisconnectFrame`, DISCONNECT in
  `v2::isConnectFrame`, `ProtocolEngine`'s 44-byte legacy DISCONNECT framing) on 2026-12-05.

Special value:
- `DISCONNECT_SEQ = 0xFFFF`

## Frame Types (Current Status)

| Type | Value | Family | Current Runtime Usage |
|---|---:|---|---|
| `PING` | `0x01` | Raw | Active |
| `PONG` | `0x02` | Raw | Active |
| `PROBE` | `0x10` | Control | Defined, currently ignored by Connection |
| `PROBE_ACK` | `0x11` | Control | Defined, currently ignored by Connection |
| `CONNECT` | `0x12` | Connect | Active |
| `CONNECT_ACK` | `0x13` | Connect | Active |
| `CONNECT_NAK` | `0x14` | Connect | Active |
| `DISCONNECT` | `0x15` | Control | Active (20-byte ControlFrame, `seq = DISCONNECT_SEQ`; the ConnectFrame form is neither sent nor accepted since 2026-12-05) |
| `KEEPALIVE` | `0x16` | Control | Defined, not used in current flow |
| `MODE_CHANGE` | `0x17` | Control | Active |
| `IDENT` | `0x18` | Control | Active (station identification: the sender's callsign, `Flags::STATION_ID`; INV-STATION-ID-001) |
| `ACK` | `0x20` | Control | Active (also built by `makeNack` to carry the SACK bitmap) |
| `NACK` | `0x21` | Control | Active (whole-frame resend; bitmap 0) |
| `TURNOVER` | `0x22` | Control | Active (the sender yields the DATA turn) |
| `TURN_REQUEST` | `0x23` | Control | Active (the receiver asks for the next DATA turn) |
| `FILE_CANCEL` | `0x24` | Control | Active (abort the file transfer on both peers; `payload[0]` = the cancelled transfer's id, 0 = unnamed - INV-FILE-CANCEL-ID-001) |
| `BURST_HEADER` | `0x25` | Control | Active (the burst descriptor before an OFDM data group) |
| (reserved) | `0x26` | — | Formerly `GROUP_ACK`; removed 2026-12-05 (no sender; the burst transport is acknowledged by tone ACKs) |
| (reserved) | `0x27` | — | Formerly `GROUP_NACK`; removed 2026-12-05 (no sender) |
| `DATA` | `0x30` | Data | Active |
| `DATA_START` | `0x31` | Data | Not emitted; received as a bare binary block from an older sender |
| `DATA_CONT` | `0x32` | Data | Not emitted; received as a bare binary block from an older sender |
| `DATA_END` | `0x33` | Data | Not emitted; received as a bare binary block from an older sender |
| (reserved) | `0x34` | - | **Reserved, never reuse.** Was `DATA_REPAIR` (MC-DPSK repair of single codewords of a v2 DATA codeword chain), removed 2026-12-04 with the chain itself; `isDataFrame` is `0x30..0x33` |
| `BEACON` | `0x40` | Control | Defined, not used in current flow |

## Flags

`v2::Flags` bit layout:
- Bit 0: `VERSION_V2` (`0x01`)
- Bit 1: `URGENT` (`0x02`) — no DATA writer uses it as "urgent": on DATA it is
  `PHYSICAL_BURST_END` (the last frame of a non-interleaved OFDM burst, stamped by the streaming
  encoder), on an ACK `TURN_REQUEST` (the receiver has DATA queued)
- Bit 2: `COMPRESSED` (`0x04`)
- Bit 3: `ENCRYPTED` (`0x08`) — never implemented; on DATA it is `EPOCH_REBASE` (the frame's seq is
  the sender's window base in its move epoch)
- Bit 4: `MORE_FRAG` (`0x10`)
- Bit 5: `FINAL` (`0x20`)
- Bits 6-7: on DATA the 2-bit move epoch (`EPOCH_MASK`, `epochFromFlags` / `epochToFlags`); on
  CONNECT_ACK bit 6 is `CONNECT_FORCED_PROFILE` (the responder's operator-forced rung); on CONNECT
  bit 7 is `CONNECT_TONE_ACK_OK` (the initiator hears a tone CONNECT_ACK). The
  code-rate-in-flags markers (`RATE_1_4` .. `RATE_3_4`) these bits were reserved for were never
  implemented and no longer exist.

Current practical notes:
- `MORE_FRAG` is actively used for message/file chunk continuation.
- File compression signaling uses `FileFlags::COMPRESSED` in file metadata payload, not DataFrame `Flags::COMPRESSED`.
- `FINAL` marks the last frame of a transfer (the receiver echoes it on its SACK); rate travels in
  MODE_CHANGE / CONNECT_ACK / BURST_HEADER and the tone ACK's rung word, never in flags.

## Connection Lifecycle

### Initiator path

1. `connect(remote)` enters `PROBING` and sends raw `PING`.
2. On `PONG`, enters `CONNECTING` and sends `CONNECT` ConnectFrame.
3. On `CONNECT_ACK`, applies negotiated waveform + initial data mode and enters `CONNECTED`.

### Responder path

1. On valid `CONNECT` in `DISCONNECTED`, negotiates waveform/mode.
2. Sends `CONNECT_ACK` carrying:
- negotiated waveform
- initial modulation
- initial code rate
- measured SNR
3. Enters `CONNECTED` as responder.

### Tone CONNECT_ACK (INV-HANDSHAKE-TONE-ACK-001, 2026-12-08)

To a CONNECT carrying `CONNECT_TONE_ACK_OK` the responder answers with one tone burst instead of the
CONNECT_ACK frame when the tone is the shorter on the air (it is 34 symbols at the staircase rung for
the responder's reading: 0.4-3.4 s, against a 3.3 / 5.0 s frame wideband and 6.0 / 9.5 s at 500 Hz).
Its 32 information bits (`protocol/connect_ack_tone.hpp`, LSB first):

| Bits | Field |
|---|---|
| 0-1 | waveform: 0 MC_DPSK, 1 OFDM_CHIRP, 2 OFDM_NARROW (3 invalid) |
| 2-5 | modulation (`Modulation` 0-12; 9 invalid) |
| 6-8 | code rate (`CodeRate` R1_4..R7_8; 7 invalid) |
| 9-12 | data-frame codewords - 1 |
| 13-15 | ladder rung (`LadderRungId` 0-6; 7 invalid) |
| 16 | operator-forced profile |
| 17 | PHY_MASK_V1 negotiated |
| 18-22 | the responder's reading: -20 dB + 2 dB x q |
| 23-25 | its fading index: 0 unknown, else 0.2 x (q - 1) |
| 26-31 | its transmit release: 40 ms x q, rounded up |

The word rides the tone ACK payload's 32 CRC-covered information bits (`connectAckTonePayload`), and the
CRC-12 is computed in the call's domain (`connectAckCrcDomain(initiator hash, responder hash)`, XORed
into the CRC; data ACKs are domain 0): it verifies only at that call's initiator. The band is the call's
(500 Hz plan for a 500 Hz call). The responder's callsign is not on the air at the connect; it goes out
in its first IDENT (Station Identification).

With auto-accept off (GUI "Ask before accepting calls", TNC `LISTEN ASK`) step 1 parks the CONNECT
for the operator (`Connection::parkInboundConnect`; one call at a time, a second caller is not
answered; the caller's retries refresh it). Accept runs the same answer path as auto-accept
(`answerInboundConnect`); reject sends `CONNECT_NAK` addressed by the caller's hash. The answer
goes at once while the caller still listens for its last CONNECT - within interval - 3A of its
reception (`Connection::parkedCallAnswerWindowMs`: interval = `connectRetryIntervalMs` = 4A + 30 ms,
A = `connectControlFrameAirtimeMs`; ~5 s wideband) - else on the reception of its next CONNECT. A call
whose caller is silent past 1.5 x interval + interval + 30 ms + A (`parkedCallSilenceLimitMs`, ~56 s
wideband) is withdrawn.

### Handshake confirmation behavior

- Initiator: handshake is confirmed immediately on `CONNECT_ACK`.
- Responder: waits for first valid post-ACK frame from initiator
  (`Connection::maybeConfirmResponderHandshake`).
- Responder: no timer confirms the handshake. After the initiator's CONNECT retry window it stays
  quiet until a real post-CONNECT frame arrives (a duplicate CONNECT means the initiator is still in
  setup). A handshake never confirmed 240 s after the CONNECT_ACK releases the half-open session
  (one-way CONNECT_ACK loss). (Until 2026-02 a 2200 ms timer forced the confirmation.)

### Connect waveform

- The connect waveform is `MC_DPSK` (wideband or narrowband chirp; the answering station follows
  the chirp it hears).
- The CONNECT family is the 2-codeword DBPSK R1/4 frame, or one R1/2 codeword: on DBPSK for the
  fast first CONNECT (PONG read >= 6 dB, INV-HANDSHAKE-FAST-001), on 16-FSK for a CONNECT retry and
  the answer to an M-FSK CONNECT (`Modulation::MFSK16` inside MC-DPSK, `gui/modem/handshake_mfsk.hpp`).
- The `WaveformMode::MFSK` value (0x03) stays reserved: 16-FSK is an MC-DPSK modulation, not a
  waveform mode.

## Negotiation and Mode Selection

Negotiation inputs:
- Local capabilities
- Remote capabilities
- Remote preference (or `AUTO`)
- Local preference (or `AUTO`)
- Measured SNR
- Fading index
- Optional forced modulation/code rate from initiator

Selection logic source:
- `recommendWaveformAndRate(...)` (waveform, on `connectSelectionSnrDb`)
- `recommendDataMode(...)` (data modulation and rate for the negotiated waveform)
- `selectCoherentOFDM(...)` / `selectOFDMCodeRate(...)` (its rate half) / `selectNarrowCoherentOFDM(...)`
- `capInitialOFDMRate(...)`
- `connection_policy::selectLadderRung(...)` (the MC-DPSK rung) and
  `connection_policy::committedModulationFor(...)` (what a forced profile commits)

The connect-time OFDM (modulation, code rate) thresholds live in the ladder tables of
`src/protocol/waveform_selection.hpp`: `kWideCoherentLadder` (walked by `selectCoherentOFDM`;
`selectOFDMCodeRate` is its rate) and `kNarrowCoherentLadder` (500 Hz). In a session the receiver
authority chooses the rung (`connection_rate.cpp`). Keep
`tests/test_waveform_policy.cpp` as the regenerable boundary record
instead of copying the ladder into this protocol overview.

Current waveform auto-selection (on the PAPR-judged selection SNR, `connection_policy::ofdmEntryFloorFor`):
- `MC_DPSK`: below the class's OFDM entry floor (AWGN 0.5 / Good 2.0 / Moderate 14 dB; Poor never)
- `OFDM_CHIRP`: at or above it
- `OFDM_COX`: removed (enum `0x00` reserved)
- `OFDM_NARROW`: never picked automatically (`recommendWaveformAndRate` returns only MC_DPSK /
  OFDM_CHIRP); `selectNegotiatedMode` reaches it when a station asks for it (forced waveform, the
  GUI/TNC 500 Hz bandwidth) or the responder heard a narrowband chirp

Current data modulation policy:
- OFDM is coherent-only (it carries BPSK, QPSK, 8PSK (`QAM8`), 16/32/64QAM; differential OFDM was
  removed 2026-05-31). At
  connect `selectCoherentOFDM` (wideband) or `selectNarrowCoherentOFDM` (500 Hz) picks modulation
  and rate; in a session the receiver commands the rung (rung words 1..12 on its tone ACK) and the
  EVM / per-carrier MI climb reaches the dense rungs. Exact gates live in
  `src/protocol/waveform_selection.hpp` and `tests/test_waveform_policy.cpp`.
- MC-DPSK: the connect pick's ladder rung (`ladderRungForId`: ROBUST_LOW 16-FSK, ROBUST_MID
  16-FSK-F, ROBUST / STANDARD DQPSK, all R1/4 at sps 1024), then the receiver's rung commands
  (words 13..15, INV-MCDPSK-RATE-001).
- Forced profiles (`ULTRA_FORCE_DATA_MOD` / `ULTRA_FORCE_DATA_RATE`, the GUI's expert list,
  `ultra_tnc --mod`): a modulation the OFDM band cannot carry (DQPSK, D8PSK, QAM256) is committed
  as QPSK (`connection_policy::committedModulationFor` -> `ofdm_link_adaptation::ofdmCarriedModulation`;
  MC-DPSK keeps its own modulations). Both stations apply the rule: the responder's one answer path
  (`Connection::answerInboundConnect` -> `answerConnect`, which an operator's accept of a parked call
  runs too) before the CONNECT_ACK, and the initiator's
  forced-profile conflict check on the CONNECT_ACK, so the session connects on QPSK at both ends
  instead of splitting the protocol from the PHY (BUG-FORCED-DIFFERENTIAL-OFDM-SPLIT, 2026-12-05).
  A CONNECT_ACK with `Flags::CONNECT_FORCED_PROFILE` tells the initiator to keep the responder's
  forced rung for the whole session.

## Encoding/Decoding Strategy by Waveform

### MC-DPSK path

Three frame kinds, nothing else (`StreamingEncoder`, MC-DPSK branch):
- Control frames (20 bytes, `isControlFrame`): one R1/4 LDPC codeword (`encodeFrameWithLDPC`),
  encoded as-is (no whitening, no interleaving).
- The CONNECT family: the fixed 2-codeword R1/4 frame with frame-level interleaving
  (`encodeFixedFrame`; the encoder sets `TOTAL_CW` to `kConnectFrameCodewords` and re-computes the
  CRCs), or the one-codeword R1/2 handshake frame (fast DBPSK / 16-FSK, above).
- DATA: the session's compact frame only (below, INV-MCDPSK-FRAME-001), else refused.

Typical handshake observation:
- The 36-byte ConnectFrame goes out as a fixed 2-codeword interleaved R1/4 frame (the
  receiver waits for `kConnectFrameCodewords` when CW0 alone does not decode)

### OFDM path

Two distinct paths are used.

1. Control frames (`isControlFrame == true`, all 20-byte `ControlFrame`s, DISCONNECT included)
- Encoded as 1-CW control at the hardened profile: QPSK R1/4
  (`streaming_control_profile::profileForDataMode`, `kWideOFDMControlModulation`; DQPSK until
  OFDM became coherent-only)
- Receiver first tries OFDM control-profile decode before data-profile decode
- Whitened (2026-11-10, INV-FRAME-WHITEN-001): the sender XORs the 20 frame bytes with the fixed
  sequence `v2::kControlFrameWhitening` before LDPC encoding, so the header cannot line the
  symbol's carriers up into a peak. A whitened frame decodes to the whitened magic `38 50`; the
  receiver XORs it back (`v2::unwhitenControlCodeword`, in its LDPC codec wrapper). Raw-magic frames
  (`55 4C`: MC-DPSK control frames, an older unwhitened sender) are accepted unchanged; a
  pre-2026-11-10 receiver cannot read whitened frames. Every OFDM sender whitens (the
  `ULTRA_CONTROL_WHITEN` switch is gone).

2. Non-control frames (DATA; the CONNECT family never goes on OFDM)
- ONE turbo codeword over the whole frame, cw x 648 air bits (`encodeTurboFixedFrame`), cw = the
  session's data-frame codeword count (`data_frame_cw_count_`; the 500 Hz frame is 8,
  `kNarrowOFDMFrameCodewords`). Turbo is the only OFDM data-frame code since 2026-12-04 (the LDPC
  data frame - N LDPC codewords with frame and channel interleaving, `ULTRA_DATA_FEC` - was deleted).
- Data payload capacity depends on code rate and cw

Fixed 4-CW payload capacities (`getFixedFramePayloadCapacity`, v2 layout; a session's compact frame
carries 11 bytes more, `ofdmSessionPayloadCapacity`):
- `R1/4`: 61 bytes
- `R1/2`: 141 bytes
- `R2/3`: 197 bytes
- `R3/4`: 221 bytes

3. Compact OFDM DATA frames (2026-11-12, INV-OFDM-FRAME-001, `protocol/ofdm_data_frame.hpp`).
With turbo data frames (one codeword per frame), a sender inside a session sends DATA frames in a
compact layout instead of the v2 one (same air geometry, same turbo code, same information size
cw x the rate's bytes per 648-bit block, a CRC-32C seeded from the direction's callsign hashes):
- `FLAGS(1) SEQ(2) POS(1) LEN(2) HCRC(2) PAYLOAD(LEN) PAD`
- `POS` = `(index << 4) | (count - 1)`: this frame is DATA frame `index` of the `count` (1..16) of
  its physical turn; `0xF0` = not known
- `HCRC` = CRC-16 over bytes 0-5 XOR the session seed's low 16 bits, so a failed decode's hard
  decisions still identify the frame for chase combining
- The type is implicit (DATA) and addressing costs no byte (the seeded CRC fails for any other
  session). Payload = information bytes - 8 (v2: - 19): cw 4 at R1/4 carries 72 bytes, not 61.
- The receiver accepts both layouts in one turbo decode (seeded CRC = compact, plain = v2) and
  rebuilds the v2 frame, so the protocol above the modem is unchanged. A decoded member's `POS`
  gives a group whose descriptor was lost its N (and its end time); a lone member's `POS` sets the
  turn's air end. (`ULTRA_OFDM_COMPACT_FRAME`, which kept the v2 layout, was removed 2026-11-29; burst pad
  frames and sessionless senders still use the v2 layout, which every receiver accepts.)
- Since 2026-12-04 a session DATA frame that does not fit the compact layout is REFUSED by the
  encoder (an empty encode: nothing goes on the air), never sent in the v2 layout (8 bytes less
  room: its tail was truncated). The protocol cuts every chunk to the compact capacity
  (`ofdmSessionPayloadCapacity`). A burst pad frame keeps the v2 layout, and so does DATA outside a
  session (no addresses: `ultra ptx`, `measure_ack_fer`); a frame larger than the v2 layout is
  refused, not truncated.

MC-DPSK DATA frames (INV-MCDPSK-FRAME-001, `protocol/mcdpsk_frame.hpp`) go on the air only as the
session's compact frame: one turbo codeword of the session's codewords x 648 air bits, a 4-byte
header (`FLAGS SEQ(2) LEN`), a CRC-32C seeded from the direction's callsign hashes. Since 2026-12-04
the encoder refuses MC-DPSK DATA outside a session or larger than that frame (an empty encode); the
v2 DATA codeword chain it fell back to (a 17-byte header codeword, `0xD5`-marked continuation
codewords) is gone on both ends, and with it the codeword repair (`DATA_REPAIR`, type `0x34` now
reserved; NACK codeword bitmaps; the receiver's partial-frame slots). An MC-DPSK v2 frame is a
one-codeword control frame or the handshake (the fixed CONNECT family, the FAST and 16-FSK handshake
frames).

4. The burst descriptor's header seq is the sender's window anchor (2026-11-12,
INV-DESC-WINDOW-001, `protocol/descriptor_window_anchor.hpp`). It was always 0 on the unified-seq
path; it now reads `present(1) epoch(2) tx_base mod 8192 (13)` (bit 15 down). The receiver adopts
the sender's ARQ era and base from it before decoding the group, so a group that fails entirely
after a rate change is answered in the sender's era, and a lost era-head frame no longer leaves
the receiver unanchored. (Its `ULTRA_DESCRIPTOR_WINDOW_ANCHOR=0` switch was frozen at the default
2026-11-29; every sender writes the anchor, a receiver still ignores a word without the present bit.)

## ARQ Semantics (Selective Repeat)

ULTRA connection currently uses `SelectiveRepeatARQ`.

### ACK meaning

ACKs are cumulative plus selective bitmap:
- `ACK.seq` = cumulative base (`rx_base_seq - 1`, the highest frame received in order)
- The SACK rides an ACK built by `ControlFrame::makeNack` (type overridden to ACK): the 32-bit
  `NackPayload::cw_bitmap` word carries the window bitmap in bits 0-15 and the move-epoch echo in
  bits 16-17 (`selective_repeat_arq_policy::decodeSackBitmap`)
- On OFDM (and MC-DPSK) the SACK normally goes as a tone-burst ACK instead of a control frame
  (`SelectiveRepeatARQ` tone-burst transport, `waveform/tone_burst_ack/`): base seq (low 6 bits),
  a 16-bit `frame_mask` (`kToneBurstAckWindowCapFrames`), the receiver's 5-bit rung word
  (`rate_hint` + `rung_cmd`), the drive advisory and the move-epoch echo (`ToneBurstAckPayload`).
  The window may never exceed the 16-bit mask

Sender behavior:
- Advance base cumulatively through `ACK.seq`
- Mark additional received frames from bitmap bits
- Detect base-hole patterns and trigger fast retransmit logic

### NACK meaning

- `NACK.seq` references sequence
- A NACK triggers the retransmit of that whole frame (selective repeat at frame level)
- The payload's 32-bit bitmap field (`NackPayload::cw_bitmap`) is 0 on a NACK; on an ACK built by
  `makeNack` it carries the SACK bitmap. Until 2026-12-04 a nonzero bitmap on a NACK named failed
  codewords of an MC-DPSK v2 DATA chain and drew a `DATA_REPAIR` (0x34, now reserved); a receiver no
  longer sends one, and a sender resends the whole frame whatever the bitmap

### Runtime ARQ configuration by mode

When entering `CONNECTED`, `Connection::configureArqForCurrentDataMode` (re-run on every rate or
waveform change) sets, per waveform (the 2026-02 values - MC-DPSK window 1 / 18 s, OFDM window 4 /
120 ms SACK / `computeOfdmAckTimeoutMs` - are gone):

MC-DPSK:
- window = timing-derived 1..3: `connection_policy::mcDpskWindowSizeForTiming` grows the window
  while the burst stays within ~19 s of air, capped at `kMcDpskMaxWindow` = 3 (the round-trip-safe
  cap since 2026-07-01; `ULTRA_MCDPSK_WINDOW_CAP=N` caps it further for A/B); a young fallback spell
  or an up-step probe caps the frames in flight (`mcDpskTxInFlightCap`)
- ack timeout = `computeMCDPSKAckTimeoutMs` per outstanding-frame count (a table, so one frame's
  resend waits one frame's round trip), floored for DBPSK at sps >= 2048
- partial-SACK hold = `mcDpskPartialSackHoldMs` (one frame's airtime + margin), fed to the
  receiver and to the sender's timeout alike
- sack delay = `kCarrierSenseSackCoalesceMs` (30 ms), one ACK (no repeat)

OFDM_CHIRP (wideband):
- window = `connection_policy::ofdmWindowSize(mod, rate)`: 16 (`kCoherentWideOFDMWindowFrames` =
  `kToneBurstAckWindowCapFrames`) at a coherent modulation and rate >= R2/3, else 8
  (`kWideOFDMWindowFrames`); a `static_assert` keeps both within the 16-bit tone-ACK mask. A
  key-down carries at most an ~8.6 s airtime budget (`configuredBaseBurstAirtimeMs`, applied by
  `prepareUnifiedBurstWindow`)
- max retries = 15
- sack delay = one frame + one ACK + 30 ms, sliding on data; tail SACK `wideOFDMSackTailDelayMs`
- one tone ACK per burst (a lost one is backstopped by the ARQ resend)
- ack timeout = `computeWideOFDMAckTimeoutMs(...)` for the window's burst

OFDM_NARROW (500 Hz):
- window = two bursts, `narrowOFDMArqWindowFrames(cw)` = 2 x `narrowOFDMBurstFrames(cw)`: 4 at the
  default 8-codeword frame (a burst is 16 codewords = 2 frames), capped at the tone-burst ACK's
  16-bit frame mask (`kToneBurstAckWindowCapFrames`; only a forced 1-codeword frame reaches it:
  one 16-frame burst)
- max retries = 15, sack delay 30 ms, one ACK (no repeat)
- ack timeout = one burst's, `computeNarrowOFDMAckTimeoutMs(...)`

The adaptive RTT estimator then refines the timeout (`SelectiveRepeatARQ::currentAckTimeoutMs()`).

Additional reliability logic present:
- stale ACK guard
- far-future ACK guard
- duplicate ACK dedup window
- hole-based fast retransmit
- hole-probe retransmit timer

One ACK per acknowledgement in every mode: the delayed ACK-repeat queue (a repeat count that was 1 on
every path) was deleted 2026-12-06.

## Callsigns (INV-CALLSIGN-CODEC-001, 2026-12-10 - WIRE BREAK)

A callsign is a BASE of 3-11 characters `A-Z 0-9 /` ('/' only between two parts: `VE3ABC/P`,
`VP2V/VE2ABC`, `VE3/W1ABC/P`) and an optional SSID `-0`..`-15` as written (`-0` is not "none", no
leading zero). `protocol::parseCallsign` is the rule at every entry (GUI, TNC MYCALL/CONNECT, the
console, `ultra_tnc --callsign`, the callbook); what it refuses is refused with its reason, never cut.
The hash (`hashCallsign`) covers the full text, unchanged for every callsign of 8 characters or fewer.

Codec (big-endian, base characters digits 1..37 of base 38 in alphabet order `A-Z 0-9 /`, 0 = past the
end, first character most significant):

| Form | Bytes | Value | Carries | Frames |
|------|-------|-------|---------|--------|
| call64 | 8 | 11 base digits x 17 + SSID code (0 none, 1..16 = -0..-15); < 2^62 | the full callsign | CONNECT / CONNECT_ACK / CONNECT_NAK `SRC_CALL`; IDENT (`SEQ` + payload) |
| call48 | 6 | 9 base digits; < 38^9 < 2^47.3 (bytes 0-1 never 0xFFFF) | a base of <= 9, no SSID | DISCONNECT, the close's ACK |
| marker | 6 | exactly 38^9 | "a 10-11 character base: see the IDENT keyed ahead" | DISCONNECT, the close's ACK |

## Station Identification (INV-STATION-ID-001, 2026-12-08)

A control frame names its sender when it carries `Flags::STATION_ID` (0x10, control frames only):

- `IDENT` (0x18): the full callsign, call64 over its `SEQ` (2) and payload (6) bytes (until 2026-12-10:
  seq 0, the payload base 39, 8 characters)
- `DISCONNECT` and the close's ACK (`makeCloseAck`: an ACK at DISCONNECT_SEQ): the base, call48; the SSID
  is not part of a licensed callsign, and `v2::stationIdOf` recovers it as the one of {none, -0..-15}
  whose text hashes to `src_hash`. A base of 10-11 characters puts the marker there instead and keys an
  IDENT ahead of EVERY copy of the frame, in the same key-down (`Connection::renderTeardownIdentLeadIfNeeded`):
  one more control key-down, which the close's retry, ACK-repeat and hard-timeout timers count on the side
  that pays it (`disconnectControlKeydownMs` / `peerDisconnectControlKeydownMs`)
- a receiver accepts an ID only when it hashes to the frame's `src_hash` (`v2::stationIdOf`), and
  `isDisconnectAck` requires the flag with a call48 or the marker, so a SACK whose base is 0xFFFF is
  never one

In a session each station sends an `IDENT` at the head of its next transmission once 8 minutes have
passed since its last (`Connection::kStationIdIntervalMs`): the data sender ahead of a burst, in the same
key-down; the receiver ahead of a tone ACK, in the same key-down, where the ACK keeps its staircase rung,
and past 9.5 minutes (`kStationIdHardLimitMs`) ahead of any ACK. The sender's round deadline includes the
IDENT's airtime.

## Disconnect Hardening

### Initiator side

- Sends `DISCONNECT` as a 20-byte ControlFrame (`ControlFrame::makeDisconnect`) with
  `seq = DISCONNECT_SEQ` (0xFFFF), with a full chirp+LTS anchor on OFDM (a link-state transition
  token, like TURNOVER / TURN_REQUEST)
- Enters `DISCONNECTING`
- Retransmits DISCONNECT up to `DISCONNECT_MAX_RETRIES` (3) times, at
  `Connection::disconnectRetryIntervalMs`: on wideband OFDM the control ACK deadline, the control
  round trip or the channel's decorrelation time; elsewhere the full request/answer exchange
  (an MC-DPSK control frame is 2.3-4.9 s on the air); never under 5 s
  (`DISCONNECT_RETRANSMIT_FLOOR_MS`). The 2026-02 "every 5 s" fixed interval keyed every MC-DPSK
  retry over the peer's ACK (BUG-DISCONNECT-TIMING-NON-OFDM)
- Times out on `disconnectHardTimeoutMs`: `disconnect_timeout_ms` (30 s) on wideband OFDM, else
  stretched so every retry keeps a full response window

### ACK qualification during disconnect

While in `DISCONNECTING`, only ACK with `seq == DISCONNECT_SEQ (0xFFFF)` is accepted as disconnect confirmation.

This prevents stale data ACKs from being misinterpreted as disconnect ACK.

### Responder side grace period

On DISCONNECT reception (`Connection::handleDisconnect`):
- Sends the ACK (`seq = DISCONNECT_SEQ`) immediately, on the waveform the DISCONNECT arrived on,
  and tells the host at once (`on_peer_closed_`)
- Stays connected for the grace period `disconnectResponderGraceMs`: through the initiator's last
  useful retry plus one control key-down (never under 5 s, `DISCONNECT_GRACE_LEGACY_MS`)
- Re-ACKs a duplicate DISCONNECT reactively; proactive repeats are capped
  (`disconnectAckMaxProactiveRepeats`, at most 2, at `disconnectAckRetransmitMs`, never under 2 s)
- A crossed close (both stations sent DISCONNECT) suppresses the local retries
- Drops to disconnected when grace expires; a new CONNECT during the grace ends it at once

## Fragmentation and Reassembly

### Message fragmentation

- OFDM fixed-frame mode fragments application messages beyond per-frame payload capacity
- Intermediate fragments carry `MORE_FRAG`
- Receiver reassembles buffered fragments; final fragment clears `MORE_FRAG`

### File transfer payload protocol

All file transfer uses `FrameType::DATA` and a payload type byte (`PayloadType`,
`protocol/file_transfer.hpp`; messages and TNC blocks use the same byte: `0x00` bare text
(receive-only), `0x04` text object, `0x05` binary object, `0x06` object resume after a geometry
change):
- `0x01` `FILE_START`: flags, transfer id (8 bits) + original size (24 bits), CRC32, filename
- `0x02` `FILE_DATA`: transfer id (8 bits) + offset (24 bits) + data chunk
- `0x03`: reserved (was `FILE_BLOCK`, the whole file in one variable-length OFDM frame; sender and
  receiver deleted 2026-12-04 - every file is FILE_START + FILE_DATA in burst groups)
- Transfer id 1..255 per sender, 0 = an older sender without identity (2026-11-23,
  BUG-FILE-CHUNK-CROSSES-TRANSFERS). The receiver drops frames of the last 8 transfers it finished
  this session; a transfer is at most 16 MiB.

Sender:
- Reads full file into memory
- Rejects files larger than the 24-bit size field (`kFileTransferMaxBytes`, 16 MiB)
- Sends one metadata chunk then data chunks
- Chunk payload is capped to the session frame's capacity (`currentDataPayloadCapacity`: the
  compact OFDM / MC-DPSK frame), and re-cut on any geometry change

Receiver:
- Validates offsets to reject duplicate/overlap/gap conditions
- Uses `MORE_FRAG` plus size rules for finalization
- Verifies CRC32 before declaring success

### Compression

File transfer compression behavior:
- Compression algorithm: Deflate via miniz
- Compression considered when input size >= 32 bytes
- `shouldCompress` uses quick sample ratio threshold `< 0.9`
- Compression flag is carried in file metadata (`FileFlags::COMPRESSED`)

## Callsign Hashing

Routing hash is 24-bit DJB2-style hash (`hashCallsign`) over sanitized callsign.

Behavior notes:
- Runtime callsign sanitization currently truncates to 8 chars.
- ConnectFrame still carries explicit callsign strings for station identification.

## Fading Index and Adaptation Inputs

Connection-level channel quality uses:
- SNR (dB)
- fading index (`freq_cv + temporal_cv` concept in waveform layer)

Operational threshold used by connection helper:
- `isFading()` true when `fading_index > 0.65`
- The class labels (entry floors, selection) use their own boundaries
  (`waveform_selection.hpp`): < 0.15 AWGN, < `kFadingGoodMax` (0.76) Good, < 1.10 Moderate, else
  Poor. ITU Poor reads ~0.5-0.65 in practice and is classified Good.

## Defined But Not Fully Active

The following protocol elements are defined in enums/constructors but not primary in current live flow:
- `PROBE`, `PROBE_ACK`, `KEEPALIVE`, `BEACON`
- `DATA_START`, `DATA_CONT`, `DATA_END` (receive-only, from older senders)
- DataFrame `Flags::COMPRESSED` generic path
- (The flag rate bits never existed as a transport signal; bits 6-7 are the move epoch.)

## Version

- `v2.5 (2026-12-05)`: frame types 0x26 / 0x27 reserved (GROUP_ACK / GROUP_NACK removed); the
  ConnectFrame-form DISCONNECT no longer accepted; CONNECT `cw_count` always 0 from this code; the
  500 Hz ARQ window capped at the tone-ACK frame mask
- `v2.4 (2026-12-05)`: re-checked against the code: OFDM_COX reserved, capability bits
  (`PHY_MASK_V1`, `ALL` = 0x70), 36-byte ConnectFrame with `tx_release_10ms`, the one-codeword
  handshake frames, control types TURNOVER..GROUP_NACK, DISCONNECT as a ControlFrame, flags (move
  epoch, `PHYSICAL_BURST_END`, `EPOCH_REBASE`, `CONNECT_FORCED_PROFILE`), coherent QPSK OFDM
  control frames, turbo OFDM DATA, the ARQ windows per waveform, the forced-profile commit rule, the
  disconnect timing, the responder confirmation (no timer)
- `v2.3 (2026-02-12)`: Spec rewritten to match current implementation behavior
- `v2.2 (2026-01-26)`: older negotiation clarification (historical)
- `v2.1 (2026-01-24)`: earlier PHY section expansion (historical)
- `v2 (2026-01-18)`: initial v2 draft (historical)

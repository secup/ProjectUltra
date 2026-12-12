#pragma once
// The v2 frames on the air: their byte layouts, the wire codes, the frame-size facts a parser
// checks, and the serializers and parsers.
//
// Part of the wire home (src/wire/, ARCHITECTURE_PLAN Layer 4): every byte and bit layout on the
// air lives in src/wire/, with static_asserts on its sizes and offsets. The names keep their
// namespaces (ultra::protocol, ultra::protocol::v2). How a frame becomes coded air bits (codeword
// split, LDPC and turbo fixed frames, control-frame whitening) is protocol/frame_v2.hpp.

#include "ultra/types.hpp"
#include "fec/ldpc_rate_blocks.hpp"
#include "wire/callsign.hpp"
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace ultra {
namespace protocol {

// ============================================================================
// Shared Protocol Types (used by both connection management and v2 frames)
// ============================================================================

// Frame flags (REMOVAL_BACKLOG 2026-12-04 KEEP: wire values; no frame sets them)
namespace FrameFlags {
    constexpr uint8_t NONE          = 0x00;
    constexpr uint8_t MORE_DATA     = 0x01;  // More frames follow
    constexpr uint8_t URGENT        = 0x02;  // High priority
    constexpr uint8_t COMPRESSED    = 0x04;  // Payload is compressed
    constexpr uint8_t ENCRYPTED     = 0x08;  // Payload is encrypted (future)
}

// Modulation modes for adaptive selection (negotiated in CONNECT)
enum class WaveformMode : uint8_t {
    // 0x00 reserved, never reuse (OFDM uses OFDM_CHIRP/OFDM_NARROW).
    OTFS_EQ    = 0x01,  // Reserved legacy value; not advertised by production builds
    OTFS_RAW   = 0x02,  // Reserved legacy value; not advertised by production builds
    MFSK       = 0x03,  // Reserved legacy value; not implemented
    MC_DPSK    = 0x04,  // Multi-Carrier DPSK for low SNR with fading (0-10 dB)
    OFDM_CHIRP = 0x05,  // Wideband OFDM with chirp sync, coherent QPSK..64QAM
    OFDM_NARROW = 0x06, // Narrowband OFDM (500 Hz, 21 carriers) for very low SNR (3-10 dB)
    AUTO       = 0xFF,  // Automatic selection (let receiver decide)
};

// Mode capabilities bitmap (for CONNECT payload)
namespace ModeCapabilities {
    // 0x01 reserved, never reuse
    constexpr uint8_t OTFS_EQ    = 0x02;  // Reserved; not in ALL
    constexpr uint8_t OTFS_RAW   = 0x04;  // Reserved; not in ALL
    constexpr uint8_t MFSK       = 0x08;  // Reserved; not in ALL
    constexpr uint8_t MC_DPSK    = 0x10;  // Multi-Carrier DPSK for low SNR with fading (0-10 dB)
    constexpr uint8_t OFDM_CHIRP = 0x20;  // OFDM with chirp sync, coherent QPSK (fading)
    constexpr uint8_t OFDM_NARROW = 0x40; // Narrowband OFDM (500 Hz, 3-10 dB)
    constexpr uint8_t PHY_MASK_V1 = 0x80; // Optional per-frame PHY carrier mask header
    // OFDM_NARROW is COHERENT OFDM on the narrowband geometry (FFT 2048,
    // 21 carriers; ModemEngine::applyOfdmGeometryFor). Advertising it never
    // changes an automatic session: the channel-SNR pick (selectLadderRungOnChannel) returns only
    // MC_DPSK / OFDM_CHIRP, so selectNegotiatedMode reaches OFDM_NARROW only when a station asks for it (forced
    // waveform, or the responder heard a narrowband chirp).
    constexpr uint8_t ALL        = MC_DPSK | OFDM_CHIRP | OFDM_NARROW;
}

const char* waveformModeToString(WaveformMode mode);

enum class LadderRungId : uint8_t {
    UNKNOWN     = 0,
    ROBUST_LOW  = 1,
    ROBUST_MID  = 2,
    ROBUST      = 3,
    STANDARD    = 4,
    OFDM_CHIRP  = 5,
    OFDM_NARROW = 6,
};

inline uint8_t packCWCountAndRung(uint8_t cw_count,
                                  LadderRungId rung_id,
                                  bool phy_mask_v1_capability = false) {
    uint8_t packed = static_cast<uint8_t>(cw_count & 0x0F);
    packed |= static_cast<uint8_t>((static_cast<uint8_t>(rung_id) & 0x07) << 4);
    if (phy_mask_v1_capability) {
        packed |= ModeCapabilities::PHY_MASK_V1;
    }
    return packed;
}

inline uint8_t unpackCWCount(uint8_t packed) {
    return static_cast<uint8_t>(packed & 0x0F);
}

inline LadderRungId unpackLadderRungId(uint8_t packed) {
    return static_cast<LadderRungId>((packed >> 4) & 0x07);
}

inline bool hasPhyMaskV1Capability(uint8_t capabilities) {
    return (capabilities & ModeCapabilities::PHY_MASK_V1) != 0;
}

inline uint8_t setPhyMaskV1Capability(uint8_t capabilities) {
    return capabilities | ModeCapabilities::PHY_MASK_V1;
}

// Helper: check if a WaveformMode is any OFDM variant (CHIRP or NARROW)
inline bool isOFDMMode(WaveformMode mode) {
    return mode == WaveformMode::OFDM_CHIRP ||
           mode == WaveformMode::OFDM_NARROW;
}

// Channel report from PROBE_ACK (link establishment)
// Contains measured channel parameters for mode selection
struct ChannelReport {
    float snr_db = 0.0f;           // Measured SNR (dB)
    float delay_spread_ms = 0.0f;  // RMS delay spread (ms)
    float doppler_spread_hz = 0.0f; // Doppler spread (Hz)
    WaveformMode recommended_mode = WaveformMode::OFDM_CHIRP;
    uint8_t capabilities = ModeCapabilities::ALL;

    // Encode to bytes for transmission (5 bytes)
    Bytes encode() const;

    // Decode from bytes
    static ChannelReport decode(const Bytes& data);
};

namespace v2 {

// Physical-only DATA padding used to keep an OFDM burst descriptor-bearing or
// to complete an interleave group. These frames are deliberately addressed
// away from the receiver and never participate in SR-ARQ identity.
inline constexpr const char* kOFDMBurstPadCallsign = "ULPAD";
inline constexpr uint16_t kOFDMBurstPadSeq = 0xFFFE;

// ============================================================================
// ULTRA Protocol v2
// ============================================================================
//
// Design goals:
// 1. Control frames fit in 1 LDPC codeword (≤20 bytes)
// 2. Data frames signal total codeword count in header
// 3. 24-bit callsign hashes for compact addressing
//
// A session's DATA frames go on the air in the compact layouts (protocol/mcdpsk_frame.hpp,
// protocol/ofdm_data_frame.hpp): one turbo codeword per frame, retransmitted whole by the
// selective-repeat ARQ. The v2 DATA frame below is their source bytes (and the layout of an OFDM
// burst pad frame); no v2 DATA codeword chain goes on the air, and nothing repairs single
// codewords of a frame.
//
// Frame structure:
//
// Control frames (1 codeword = 20 bytes):
// ┌────────┬──────┬───────┬───────┬──────────┬──────────┬─────────┬───────┐
// │ MAGIC  │ TYPE │ FLAGS │ SEQ   │ SRC_HASH │ DST_HASH │ PAYLOAD │ CRC16 │
// │  2B    │  1B  │  1B   │  2B   │    3B    │    3B    │   6B    │  2B   │
// └────────┴──────┴───────┴───────┴──────────┴──────────┴─────────┴───────┘
//
// Data frames (N codewords):
// ┌────────┬──────┬───────┬───────┬──────────┬──────────┬─────────┬─────┬───────┐
// │ MAGIC  │ TYPE │ FLAGS │ SEQ   │ SRC_HASH │ DST_HASH │TOTAL_CW │ LEN │ HCRC  │
// │  2B    │  1B  │  1B   │  2B   │    3B    │    3B    │   1B    │ 2B  │  2B   │  = 17B
// └────────┴──────┴───────┴───────┴──────────┴──────────┴─────────┴─────┴───────┘
// │                              PAYLOAD (LEN bytes)                            │
// │                              + FRAME_CRC (2B) at end                        │
// └─────────────────────────────────────────────────────────────────────────────┘
//
// Codeword layout for data frames:
//   CW0: [0x55][0x4C][TYPE][FLAGS][SEQ 2B][SRC 3B][DST 3B][TOTAL_CW][LEN 2B][HCRC 2B][payload 3B]
//   CW1+: [0xD5][INDEX][payload 18B]  (marker identifies data CWs, index = 1-254)
//   Last CW: remaining payload + 2-byte frame CRC (may have padding)
//
// This design ensures every codeword is self-identifying:
//   - 0x554C magic = header codeword (CW0)
//   - 0xD5 marker = data codeword with index following
// ============================================================================

// v2 Magic: "UL" (0x554C) - distinguishes from v1 "ULTR" (0x554C5452)
constexpr uint16_t MAGIC_V2 = 0x554C;

// Data codeword marker (0xD5) - identifies continuation codewords (CW1+)
// Bit pattern 11010101 is balanced (good RF properties)
constexpr uint8_t DATA_CW_MARKER = 0xD5;

// Bytes per LDPC codeword (R1/4: k=162 bits = 20.25 bytes, use 20)
constexpr size_t BYTES_PER_CODEWORD = 20;

// CW1+ (Data) codewords open with a 2-byte header (marker + index); CW0 carries the frame header.
constexpr size_t DATA_CW_HEADER_SIZE = 2;      // Marker + Index in CW1+

// The magic's two bytes, in the order they open every serialized v2 frame ('U', 'L').
inline constexpr uint8_t kMagicByte0 = static_cast<uint8_t>((MAGIC_V2 >> 8) & 0xFF);
inline constexpr uint8_t kMagicByte1 = static_cast<uint8_t>(MAGIC_V2 & 0xFF);

// ============================================================================
// Byte layouts (offsets in bytes; multi-byte fields big-endian unless noted)
// ============================================================================
namespace layout {

// The v2 header: the first 12 bytes of every control and data frame.
namespace header {
inline constexpr size_t kMagic = 0;       // 2: MAGIC_V2
inline constexpr size_t kType = 2;        // 1: FrameType
inline constexpr size_t kFlags = 3;       // 1: Flags
inline constexpr size_t kSeq = 4;         // 2
inline constexpr size_t kSrcHash = 6;     // 3: the sender's 24-bit callsign hash
inline constexpr size_t kDstHash = 9;     // 3: the addressee's (kBroadcastHash: every station)
inline constexpr size_t kCommonBytes = 12;
// A data frame's header goes on (DataFrame::HEADER_SIZE bytes, then the payload and its CRC):
inline constexpr size_t kTotalCw = 12;    // 1: the codeword count of the frame that carries it
inline constexpr size_t kPayloadLen = 13; // 2
inline constexpr size_t kHeaderCrc = 15;  // 2: CRC-16 over bytes [0, kHeaderCrc)
inline constexpr size_t kDataHeaderBytes = 17;
static_assert(kType == kMagic + 2 && kFlags == kType + 1 && kSeq == kFlags + 1 &&
                  kSrcHash == kSeq + 2 && kDstHash == kSrcHash + 3 && kCommonBytes == kDstHash + 3,
              "the v2 header's fields tile its 12 bytes");
static_assert(kTotalCw == kCommonBytes && kPayloadLen == kTotalCw + 1 &&
                  kHeaderCrc == kPayloadLen + 2 && kDataHeaderBytes == kHeaderCrc + 2,
              "the data frame header's fields tile its 17 bytes");
}  // namespace header

// A control frame: the v2 header, a 6-byte payload, a CRC-16 over everything before it.
namespace control {
inline constexpr size_t kPayload = header::kCommonBytes;  // 6
inline constexpr size_t kPayloadBytes = 6;
inline constexpr size_t kCrc = kPayload + kPayloadBytes;  // 2: CRC-16 over bytes [0, kCrc)
inline constexpr size_t kBytes = kCrc + 2;
static_assert(kBytes == 20, "a control frame is one R1/4 codeword's 20 information bytes");
}  // namespace control

// Payload layouts of the control frames that carry one (offsets into the 6-byte payload).
namespace mode_change {  // MODE_CHANGE (ControlFrame::makeModeChange / getModeChangeInfo)
inline constexpr size_t kModulation = 0;   // Modulation
inline constexpr size_t kCodeRate = 1;     // CodeRate
inline constexpr size_t kSnr = 2;          // encodeSNR
inline constexpr size_t kReason = 3;       // ModeChangeReason
inline constexpr size_t kFadingIndex = 4;  // encodeFadingIndex
inline constexpr size_t kCwRung = 5;       // packCWCountAndRung
static_assert(kCwRung + 1 == control::kPayloadBytes, "MODE_CHANGE fills the control payload");
}  // namespace mode_change
namespace burst_header {  // BURST_HEADER, the burst descriptor (makeBurstHeader / getBurstHeaderInfo)
inline constexpr size_t kGroupSize = 0;   // DATA frames in the group
inline constexpr size_t kCwPerFrame = 1;  // codewords per frame (kMin..kMaxFixedFrameCodewords)
inline constexpr size_t kModulation = 2;  // Modulation
inline constexpr size_t kCodeRate = 3;    // CodeRate
inline constexpr size_t kFlags = 4;       // ControlFrame::BURST_FLAG_*
inline constexpr size_t kLiftingZ = 5;    // kLiftingZValue; receivers do not read it
inline constexpr uint8_t kLiftingZValue = 27;
static_assert(kLiftingZ + 1 == control::kPayloadBytes, "the descriptor fills the control payload");
}  // namespace burst_header
namespace sack {  // NACK / SACK (NackPayload)
inline constexpr size_t kFrameSeq = 0;  // 2
inline constexpr size_t kBitmap = 2;    // 4
static_assert(kBitmap + 4 == control::kPayloadBytes, "the SACK payload fills the control payload");
}  // namespace sack
namespace file_cancel {  // FILE_CANCEL
inline constexpr size_t kTransferId = 0;  // the cancelled transfer's id (0: unnamed); the rest zero
}  // namespace file_cancel
// IDENT carries the sender's call64 in the seq field (its first 2 bytes, big-endian) and the
// payload (the other 6); a DISCONNECT or the close's ACK with Flags::STATION_ID carries its call48
// (or the long-callsign marker) as the payload.
inline constexpr size_t kIdentCallsignSeqBytes = 2;
static_assert(kIdentCallsignSeqBytes + control::kPayloadBytes == kCallsign64Bytes,
              "IDENT: call64 is the seq field and the payload");
static_assert(control::kPayloadBytes == kCallsign48Bytes, "the close's call48 is the payload");

// A handshake frame (ConnectFrame): the data frame header, this 15-byte payload, a frame CRC.
namespace connect {
inline constexpr size_t kCallsign = 0;      // 8: the sender's call64 (all zero: none)
inline constexpr size_t kCapabilities = 8;  // CONNECT: ModeCapabilities; CONNECT_ACK: fading index
inline constexpr size_t kWaveform = 9;      // forced / agreed WaveformMode (0xFF: AUTO)
inline constexpr size_t kModulation = 10;   // forced / agreed Modulation (0xFF: AUTO)
inline constexpr size_t kCodeRate = 11;     // forced / agreed CodeRate (0xFF: AUTO)
inline constexpr size_t kSnr = 12;          // CONNECT_ACK: encodeSNR of the responder's reading
inline constexpr size_t kCwRung = 13;       // packCWCountAndRung
inline constexpr size_t kTxRelease = 14;    // the sender's transmit release, 10 ms units
inline constexpr size_t kPayloadBytes = 15;
static_assert(kCapabilities == kCallsign + kCallsign64Bytes && kWaveform == kCapabilities + 1 &&
                  kModulation == kWaveform + 1 && kCodeRate == kModulation + 1 &&
                  kSnr == kCodeRate + 1 && kCwRung == kSnr + 1 && kTxRelease == kCwRung + 1 &&
                  kPayloadBytes == kTxRelease + 1,
              "the CONNECT payload's fields tile its 15 bytes");
}  // namespace connect

// The PHY mask header (PHYMaskHeader, 20 bytes; the PHY_MASK_V1 capability).
namespace phy_mask {
inline constexpr size_t kMagic = 0;           // 2: 'P' 'M'
inline constexpr size_t kVersionScheme = 2;   // version << 4 | scheme
inline constexpr size_t kFlags = 3;
inline constexpr size_t kPayloadProfile = 4;  // (cw - 1) << 5 | mod << 2 | rate
inline constexpr size_t kInterleaverId = 5;
inline constexpr size_t kMaskCount = 6;
inline constexpr size_t kReserved = 7;
inline constexpr size_t kActiveMask = 8;      // 8: the carrier bitmap, LITTLE-endian
inline constexpr size_t kCrc = 16;            // 2: CRC-16 over [0, kCrc), big-endian
inline constexpr size_t kInvertedCrc = 18;    // 2: the CRC XOR 0xFFFF, big-endian
inline constexpr size_t kBytes = 20;
static_assert(kVersionScheme == kMagic + 2 && kFlags == kVersionScheme + 1 &&
                  kPayloadProfile == kFlags + 1 && kInterleaverId == kPayloadProfile + 1 &&
                  kMaskCount == kInterleaverId + 1 && kReserved == kMaskCount + 1 &&
                  kActiveMask == kReserved + 1 && kCrc == kActiveMask + 8 &&
                  kInvertedCrc == kCrc + 2 && kBytes == kInvertedCrc + 2,
              "the PHY mask header's fields tile its 20 bytes");
}  // namespace phy_mask

// Big-endian fields.
inline void putBe16(uint8_t* at, uint16_t v) {
    at[0] = static_cast<uint8_t>((v >> 8) & 0xFF);
    at[1] = static_cast<uint8_t>(v & 0xFF);
}
inline void putBe24(uint8_t* at, uint32_t v) {
    at[0] = static_cast<uint8_t>((v >> 16) & 0xFF);
    at[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
    at[2] = static_cast<uint8_t>(v & 0xFF);
}
inline void putBe32(uint8_t* at, uint32_t v) {
    at[0] = static_cast<uint8_t>((v >> 24) & 0xFF);
    putBe24(at + 1, v);
}
inline uint16_t getBe16(const uint8_t* at) {
    return static_cast<uint16_t>((static_cast<uint16_t>(at[0]) << 8) | at[1]);
}
inline uint32_t getBe24(const uint8_t* at) {
    return (static_cast<uint32_t>(at[0]) << 16) | (static_cast<uint32_t>(at[1]) << 8) | at[2];
}
inline uint32_t getBe32(const uint8_t* at) {
    return (static_cast<uint32_t>(at[0]) << 24) | getBe24(at + 1);
}

}  // namespace layout

// True when `bytes` open with the v2 magic (a serialized v2 frame, or an unwhitened first codeword).
inline bool startsWithMagic(const Bytes& bytes) {
    return bytes.size() >= 2 && bytes[layout::header::kMagic] == kMagicByte0 &&
           bytes[layout::header::kMagic + 1] == kMagicByte1;
}

// Frame types
enum class FrameType : uint8_t {
    // 0x01, 0x02: reserved (PING / PONG, the bare-chirp presence probe; removed 2026-12-10 - a
    // CONNECT opens a call).

    // Control frames (1 codeword)
    PROBE       = 0x10,  // Channel probe request
    PROBE_ACK   = 0x11,  // Channel probe response
    CONNECT     = 0x12,  // Connection request (includes full callsigns)
    CONNECT_ACK = 0x13,  // Connection accepted
    CONNECT_NAK = 0x14,  // Connection rejected
    DISCONNECT  = 0x15,  // End connection
    KEEPALIVE   = 0x16,  // Maintain connection
    MODE_CHANGE = 0x17,  // Request modulation/rate change
    IDENT       = 0x18,  // Station identification: the sender's full callsign (call64 over the
                         // seq and payload bytes, INV-CALLSIGN-CODEC-001), unacknowledged; due every
                         // kStationIdIntervalMs of a session
                         // (INV-STATION-ID-001)
    ACK         = 0x20,  // Acknowledge frame
    NACK        = 0x21,  // Request retransmit of a frame (selective repeat)
    TURNOVER    = 0x22,  // Current ISS yields DATA turn to peer
    TURN_REQUEST = 0x23, // Current IRS requests the next DATA turn
    FILE_CANCEL = 0x24,  // Abort the active file transfer on both peers
    BURST_HEADER = 0x25, // One-way burst descriptor: declares the following group's decode
                         // params (group size, CW/frame, mod/rate, interleave). Fixed-format
                         // 1-CW control frame, non-interleaved, sent before the data group so
                         // the receiver decodes the group from the sender's declaration (§14.17).
    // 0x26, 0x27 reserved, never reuse: the burst transport is acknowledged by tone ACKs.
    BEACON      = 0x40,  // CQ broadcast

    // Data frames (variable codewords)
    DATA        = 0x30,  // Text/data payload
    DATA_START  = 0x31,  // First segment of large transfer
    DATA_CONT   = 0x32,  // Continuation segment
    DATA_END    = 0x33,  // Final segment
    // 0x34 reserved, never reuse: no frame is repaired codeword by codeword.
};

// Flags byte
namespace Flags {
    constexpr uint8_t NONE       = 0x00;
    constexpr uint8_t VERSION_V2 = 0x01;  // Always set for v2
    constexpr uint8_t URGENT     = 0x02;  // Bit name only; no DATA writer uses it
    // DATA-only physical-envelope marker. The streaming encoder owns this bit:
    // it clears stale copies and stamps only the last frame actually placed in a
    // non-interleaved OFDM burst. It is distinct from FINAL, which is a logical
    // transfer boundary and may still have physical group members after it.
    constexpr uint8_t PHYSICAL_BURST_END = URGENT;
    constexpr uint8_t TURN_REQUEST = URGENT;  // ACK flag: IRS has queued DATA
    constexpr uint8_t COMPRESSED = 0x04;  // Payload is compressed
    constexpr uint8_t ENCRYPTED  = 0x08;  // (reserved) no encryption is implemented
    constexpr uint8_t MORE_FRAG  = 0x10;  // More fragments follow
    constexpr uint8_t FINAL      = 0x20;  // Final frame of transfer
    // CONTROL frames only (IDENT, DISCONNECT, the close's ACK): the payload carries the sender's
    // callsign base, call48 (station identification, INV-STATION-ID-001, INV-CALLSIGN-CODEC-001). On DATA frames the
    // bit is MORE_FRAG.
    constexpr uint8_t STATION_ID = MORE_FRAG;

    // MOVE-EPOCH (BUG-ARQ-SEQ-COLLISION):
    //
    // EPOCH_REBASE (the ENCRYPTED bit, on DATA frames ONLY): stamped on a DATA frame
    // created while its seq == the sender's TX window base — i.e. "no un-retired
    // seq exists below this one in my current epoch". After a rate-change TX
    // abort (which rewinds tx_next_seq_ and re-uses seqs for DIFFERENT content)
    // this marks the exact era anchor the receiver may safely re-anchor
    // rx_base_seq_ to; anchoring to any OTHER first-heard frame of a new epoch
    // could fabricate cumulative ACKs for lost head frames (see
    // SelectiveRepeatARQ move-epoch notes).
    constexpr uint8_t EPOCH_REBASE = ENCRYPTED;
    // 2-bit TX move-epoch counter, mod 4, in bits 6-7 (the code rate travels in
    // MODE_CHANGE / CONNECT_ACK / BURST_HEADER, not in the flags).
    constexpr uint8_t EPOCH_MASK  = 0xC0;
    constexpr uint8_t EPOCH_SHIFT = 6;

    // CONNECT_ACK-only profile provenance. Bit 6 is otherwise a DATA-frame move-epoch
    // bit, so this is wire-compatible with existing peers and does not consume payload
    // space. A new initiator uses it to retain the responder's operator-forced rung for
    // the whole QSO; old peers safely ignore unknown CONNECT_ACK flag bits.
    constexpr uint8_t CONNECT_FORCED_PROFILE = 0x40;
    // CONNECT-only: the initiator hears a tone-burst CONNECT_ACK (INV-HANDSHAKE-TONE-ACK-001,
    // wire/connect_ack_tone.hpp). A responder answers a CONNECT without it with the frame.
    constexpr uint8_t CONNECT_TONE_ACK_OK = 0x80;
}

// MOVE-EPOCH helpers (DATA-frame flags bits 6-7). Pure bit accessors.
inline constexpr uint8_t epochFromFlags(uint8_t flags) {
    return static_cast<uint8_t>((flags & Flags::EPOCH_MASK) >> Flags::EPOCH_SHIFT);
}
inline constexpr uint8_t epochToFlags(uint8_t epoch) {
    return static_cast<uint8_t>((epoch & 0x3u) << Flags::EPOCH_SHIFT);
}

// Check if a type is a control frame (1 codeword = 20 bytes)
// DISCONNECT is treated as a control frame so it gets the hardened 1-CW
// control-path profile (R1/4: QPSK on OFDM, DBPSK on MC-DPSK) like ACK/NACK.
inline bool isControlFrame(FrameType type) {
    return type == FrameType::PROBE || type == FrameType::PROBE_ACK ||
           type == FrameType::KEEPALIVE || type == FrameType::MODE_CHANGE ||
           type == FrameType::ACK || type == FrameType::NACK ||
           type == FrameType::TURNOVER || type == FrameType::TURN_REQUEST ||
           type == FrameType::FILE_CANCEL ||
           type == FrameType::DISCONNECT || type == FrameType::IDENT ||
           type == FrameType::BURST_HEADER ||
           type == FrameType::BEACON;
}

// MODE_CHANGE reason codes
namespace ModeChangeReason {
    constexpr uint8_t CHANNEL_IMPROVED = 0;  // SNR increased, can use faster mode
    constexpr uint8_t CHANNEL_DEGRADED = 1;  // SNR decreased, need more robust mode
    constexpr uint8_t USER_REQUEST     = 2;  // Manual mode selection
    constexpr uint8_t INITIAL_SETUP    = 3;  // First mode negotiation after connect
    constexpr uint8_t STARTUP_PROBE_TIMEOUT = 4;  // One-shot higher-rung group was unACKed
    constexpr uint8_t STARTUP_PROBE_BEGIN = 5;  // MODE_CHANGE launch of the one-shot UP probe
}

// The SNR byte (CONNECT_ACK, MODE_CHANGE): 0.25 dB steps over -20..+43.75 dB: the 16-FSK
// handshake connects below -10 dB, so the floor must reach below it; no reading the modem makes
// exceeds ~44 dB.
inline constexpr float kSnrByteFloorDb = -20.0f;
inline uint8_t encodeSNR(float snr_db) {
    float clamped = std::max(kSnrByteFloorDb, std::min(kSnrByteFloorDb + 63.75f, snr_db));
    return static_cast<uint8_t>((clamped - kSnrByteFloorDb) * 4.0f);
}

inline float decodeSNR(uint8_t encoded) {
    return (encoded / 4.0f) + kSnrByteFloorDb;
}

// Fading index encoding.
// 0 => unavailable (for backward compatibility with older peers)
// 1..255 => 0.00..2.54 in 0.01 steps.
// The sender's fading index (INV-FADING-CLASS-001: it separates AWGN, ~0.01-0.13, from fading,
// ~0.3-0.7 on ITU Good / Moderate / Poor alike).
inline uint8_t encodeFadingIndex(float fading_index) {
    if (fading_index < 0.0f) {
        return 0;  // unknown / unavailable
    }
    float clamped = std::max(0.0f, std::min(2.54f, fading_index));
    return static_cast<uint8_t>(1 + clamped * 100.0f + 0.5f);
}

inline float decodeFadingIndex(uint8_t encoded) {
    if (encoded == 0) {
        return -1.0f;  // unknown / not provided
    }
    return (encoded - 1) / 100.0f;
}

// Check if a type is a connect frame (carries the sender's callsign: 34 bytes, kConnectFrameCodewords
// R1/4 codewords).
// DISCONNECT is not: it is a 20-byte control frame (isControlFrame); the ConnectFrame form is
// neither sent nor accepted.
inline bool isConnectFrame(FrameType type) {
    return type == FrameType::CONNECT || type == FrameType::CONNECT_ACK ||
           type == FrameType::CONNECT_NAK;
}

// Check if a type is a data frame (DATA, DATA_START, DATA_CONT, DATA_END; 0x34 is reserved)
inline bool isDataFrame(FrameType type) {
    uint8_t t = static_cast<uint8_t>(type);
    return t >= 0x30 && t <= 0x33;
}

// Frame type to string
const char* frameTypeToString(FrameType type);

// ============================================================================
// Frame geometry on the wire: the modes a peer may name, the information bytes one 648-bit block
// carries at a rate, and the codeword counts a fixed frame may have
// ============================================================================

// The code rates that have a code: the five n=648 802.11n LDPC base matrices. The turbo data frame
// is sized from the same table (its information block is cw x getBytesPerCodeword), so these are
// also the rates an OFDM data frame implements. R1/3 and R7/8 have no base matrix (the LDPC codec
// would build an unstructured R1/2-sized code for them) and are never selected or forced.
inline constexpr bool isImplementedCodeRate(CodeRate rate) {
    switch (rate) {
        case CodeRate::R1_4:
        case CodeRate::R1_2:
        case CodeRate::R2_3:
        case CodeRate::R3_4:
        case CodeRate::R5_6:
            return true;
        default:
            return false;
    }
}

// A constellation the protocol defines (the modulator and demappers have a case for it).
inline constexpr bool isWireModulation(Modulation mod) {
    switch (mod) {
        case Modulation::DBPSK:
        case Modulation::BPSK:
        case Modulation::DQPSK:
        case Modulation::QPSK:
        case Modulation::D8PSK:
        case Modulation::QAM8:
        case Modulation::QAM16:
        case Modulation::QAM32:
        case Modulation::QAM64:
        case Modulation::QAM256:
        case Modulation::MFSK16:
        case Modulation::MFSK16_FAST:
            return true;
        default:
            return false;
    }
}

// A data mode a peer may name on the wire (MODE_CHANGE, the burst descriptor, CONNECT_ACK's
// committed profile): a defined constellation and a rate with a code. A byte outside that set is
// a malformed frame - a peer bug or another build - and deserialize() refuses it like a CRC
// failure: cast into the enums, it would be sized by the codec's and modulator's defaults (one
// bit per symbol, an R1/2-sized codeword) and decoded as something the sender never sent.
inline constexpr bool isWireDataMode(Modulation mod, CodeRate rate) {
    return isWireModulation(mod) && isImplementedCodeRate(rate);
}

// A requested profile field (CONNECT's forced modulation/rate, the operator's forced setting):
// AUTO ("the responder decides") or a wire value. Anything else means AUTO.
inline constexpr bool isRequestableModulation(Modulation mod) {
    return mod == Modulation::AUTO || isWireModulation(mod);
}
inline constexpr bool isRequestableCodeRate(CodeRate rate) {
    return rate == CodeRate::AUTO || isImplementedCodeRate(rate);
}

// Number of info-block columns in the 802.11n base matrix per rate (k = blocks x 27): the one table
// (fec/ldpc_rate_blocks.hpp) the codec reads too.
inline int infoBlocksForRateBaseMatrix(CodeRate r) {
    return ldpc_rate_blocks::rateBlocks(r).info;
}

// Information bits per 648-bit codeword: R1/4=162, R1/2=324, R2/3=432, R3/4=486, R5/6=540.
// ONE table, the LDPC codec's own k (base-matrix info blocks x Z=27), sizes every frame of both
// codes - LDPC codewords and the turbo data frame. A rate without a code (!isImplementedCodeRate)
// gets the codec's own fallback geometry, never a size of its own: frame sizing can then never
// disagree with what the codec produces (BUG-R13-FRAME-SIZE-VS-CODEC: R1/3 has no code; its frame
// is the 324-bit fallback the codec builds). Not 0: a peer-declared rate reaches splitIntoCodewords, which
// writes a codeword header into a buffer of this size.
inline size_t getInfoBitsForRate(CodeRate rate) {
    return static_cast<size_t>(infoBlocksForRateBaseMatrix(rate)) * 27u;
}

// Get bytes per codeword for a given rate (info bits / 8, rounded down)
inline size_t getBytesPerCodeword(CodeRate rate) {
    return getInfoBitsForRate(rate) / 8;  // 162/8=20, 324/8=40, 432/8=54, etc.
}

// Fixed frame constants
inline constexpr int kMinFixedFrameCodewords = 1;
// Cap 16: 16 CWs/frame gives
// 16QAM the same ~1272 ms frame airtime as the proven QPSK cw8 geometry (same
// coherence exposure, HALF the LTS/header overhead per bit; 16QAM ceiling 3.3k ->
// ~3.9k). This cap is the wire/clamp LIMIT — actual selection stays per-mod/per-rate
// in recommendCWCount* (QAM16 baseline 16), and the
// coherence walk in recommendCWCountForChannel shrinks the CONNECT_ACK's count whenever frame
// airtime would exceed the coherence time of the responder's class; in a session the count is
// the rung's baseline both ends agree on (agreedFrameCodewords, 2026-12-11).
inline constexpr int kMaxFixedFrameCodewords = 16;

inline int sanitizeFixedFrameCodewords(int cw_count) {
    return std::clamp(cw_count, kMinFixedFrameCodewords, kMaxFixedFrameCodewords);
}

// ============================================================================
// PHY Mask Header (20 bytes - phase-2 carrier-mask control word)
// ============================================================================
struct PHYMaskHeader {
    static constexpr size_t SIZE = 20;
    static constexpr uint8_t MAGIC0 = 0x50;  // 'P'
    static constexpr uint8_t MAGIC1 = 0x4D;  // 'M'
    static constexpr uint8_t VERSION_V1 = 1;
    static constexpr uint8_t SCHEME_BITMAP_INTERLEAVER_V1 = 1;
    static constexpr uint8_t INTERLEAVER_CARRIER_LDPC_V1 = 0;
    static constexpr uint8_t MIN_MASK_COUNT = 1;
    static constexpr uint8_t MAX_MASK_COUNT = 8;
    static constexpr uint8_t DATA_CARRIER_COUNT = 59;
    static constexpr uint64_t ACTIVE_CARRIER_MASK = (uint64_t{1} << DATA_CARRIER_COUNT) - 1;

    uint8_t version = VERSION_V1;
    uint8_t scheme = SCHEME_BITMAP_INTERLEAVER_V1;
    uint8_t flags = 0;
    uint8_t payload_profile = 0;
    uint8_t interleaver_id = INTERLEAVER_CARRIER_LDPC_V1;
    uint8_t mask_count = MIN_MASK_COUNT;
    uint8_t reserved = 0;
    uint64_t active_mask = ACTIVE_CARRIER_MASK & ~uint64_t{1};
    uint16_t crc16 = 0;
    uint16_t inverted_crc16 = 0;

    static uint8_t packVersionScheme(uint8_t header_version, uint8_t header_scheme) {
        return static_cast<uint8_t>(((header_version & 0x0F) << 4) | (header_scheme & 0x0F));
    }

    static uint8_t packPayloadProfile(uint8_t cw_count, uint8_t mod_id, uint8_t rate_id) {
        return static_cast<uint8_t>((((cw_count - 1) & 0x07) << 5) |
                                    ((mod_id & 0x07) << 2) |
                                    (rate_id & 0x03));
    }

    uint8_t payloadCWCount() const { return static_cast<uint8_t>((payload_profile >> 5) + 1); }
    uint8_t payloadModId() const { return static_cast<uint8_t>((payload_profile >> 2) & 0x07); }
    uint8_t payloadRateId() const { return static_cast<uint8_t>(payload_profile & 0x03); }

    Bytes serialize() const;
    bool validateFields() const;

    static std::optional<PHYMaskHeader> deserialize(ByteSpan data);
};

// ============================================================================
// Control Frame (20 bytes - fits in 1 codeword)
// ============================================================================
struct ControlFrame {
    static constexpr size_t SIZE = 20;
    static constexpr size_t PAYLOAD_SIZE = 6;

    FrameType type = FrameType::PROBE;
    uint8_t flags = Flags::VERSION_V2;
    uint16_t seq = 0;
    uint32_t src_hash = 0;  // 24-bit (stored in lower 24 bits)
    uint32_t dst_hash = 0;  // 24-bit (0xFFFFFF = broadcast)
    uint8_t payload[PAYLOAD_SIZE] = {0};

    // Factory methods (by callsign)
    static ControlFrame makeAck(const std::string& src, const std::string& dst, uint16_t seq);
    static ControlFrame makeNack(const std::string& src, const std::string& dst,
                                  uint16_t seq, uint32_t cw_bitmap);
    static ControlFrame makeTurnover(const std::string& src, const std::string& dst);
    static ControlFrame makeTurnRequest(const std::string& src, const std::string& dst);
    // FILE_CANCEL names the transfer it cancels (payload[0], the FILE_START/FILE_DATA transfer id;
    // 0 = unnamed, an older peer): a confirmation of an earlier cancel never cancels the next file
    // (BUG-FILE-CANCEL-NAMES-NO-TRANSFER).
    static ControlFrame makeFileCancel(const std::string& src, const std::string& dst,
                                       uint8_t transfer_id = 0);
    uint8_t fileCancelTransferId() const { return payload[layout::file_cancel::kTransferId]; }
    // Burst descriptor (§14.17): declares the decode params of the data group that follows.
    // interleave_flags: bit0 reserved (0), bit1 = carrier-LDPC interleave, bit2 = next
    // descriptor is light, bit3 = following DATA group starts with a full chirp+LTS anchor. payload[5] always carries 27 (the
    // LDPC lifting size of every data codeword, n=648); receivers do not read it.
    static ControlFrame makeBurstHeader(const std::string& src, const std::string& dst,
                                        uint16_t seq, uint8_t group_size, uint8_t cw_per_frame,
                                        Modulation mod, CodeRate rate, uint8_t interleave_flags);
    // The DISCONNECT identifies its sender (Flags::STATION_ID, the packed callsign in the payload).
    static ControlFrame makeDisconnect(const std::string& src, const std::string& dst);
    // The close's acknowledgement: an ACK at DISCONNECT_SEQ that identifies its sender
    // (isDisconnectAck).
    static ControlFrame makeCloseAck(const std::string& src, const std::string& dst);
    // Station identification (FrameType::IDENT): the sender's full callsign, call64 over the seq
    // and payload bytes (8), unacknowledged.
    static ControlFrame makeIdent(const std::string& src, const std::string& dst);
    static ControlFrame makeModeChange(const std::string& src, const std::string& dst,
                                        uint16_t seq, Modulation new_mod, CodeRate new_rate,
                                        float snr_db, float fading_index, uint8_t reason,
                                        uint8_t cw_count = 0,
                                        LadderRungId rung_id = LadderRungId::UNKNOWN);
    // A 20-byte CONNECT_NAK. No station sends one (the handshake frames are ConnectFrames, sent as
    // the fixed CONNECT frame); CTest DualListenEngine transmits it as a first frame.
    static ControlFrame makeConnectNak(const std::string& src, const std::string& dst);

    // Serialize to exactly 20 bytes
    Bytes serialize() const;

    // Deserialize from 20 bytes
    static std::optional<ControlFrame> deserialize(ByteSpan data);

    // Calculate CRC16
    static uint16_t calculateCRC(const uint8_t* data, size_t len);

    // Helper to extract MODE_CHANGE payload
    struct ModeChangeInfo {
        Modulation modulation;
        CodeRate code_rate;
        float snr_db;
        float fading_index;
        uint8_t reason;
        // Negotiated fixed-frame CW count for the new rate. 0 means "old peer
        // / unspecified — receiver picks via recommendCWCount(rate)". Wire
        // byte: payload[5] low nibble. Bits 4..6 carry LadderRungId.
        uint8_t data_frame_cw_count;
        LadderRungId ladder_rung_id;
    };

    // Parse MODE_CHANGE payload from a ControlFrame
    ModeChangeInfo getModeChangeInfo() const {
        ModeChangeInfo info;
        namespace mc = layout::mode_change;
        info.modulation = static_cast<Modulation>(payload[mc::kModulation]);
        info.code_rate = static_cast<CodeRate>(payload[mc::kCodeRate]);
        info.snr_db = decodeSNR(payload[mc::kSnr]);
        info.reason = payload[mc::kReason];
        info.fading_index = decodeFadingIndex(payload[mc::kFadingIndex]);
        info.data_frame_cw_count = unpackCWCount(payload[mc::kCwRung]);
        info.ladder_rung_id = unpackLadderRungId(payload[mc::kCwRung]);
        return info;
    }

    // Burst-descriptor flag bits (BURST_HEADER payload[4]); bit0 is reserved (0).
    static constexpr uint8_t BURST_FLAG_CARRIER_LDPC = 0x02;  // carrier-LDPC interleave
    // 0x04 is reserved (0), never reuse.
    // The DATA group immediately following this descriptor starts with a full
    // chirp+LTS anchor rather than the normal warm light-LTS marker. The sender
    // uses this for reliability/mode-switch anchors and timeout repairs. Without an
    // explicit bit, a same-mode receiver predicts a light marker inside the
    // full chirp, performs a guaranteed-junk demodulation, then has to recover
    // by searching for the real LTS. Absent => normal light handoff.
    static constexpr uint8_t BURST_FLAG_CURRENT_GROUP_FULL_ANCHOR = 0x08;

    struct BurstHeaderInfo {
        uint8_t group_size = 0;     // frames in the group
        uint8_t cw_per_frame = 0;   // codewords per data frame
        Modulation modulation = Modulation::DQPSK;
        CodeRate code_rate = CodeRate::R1_4;
        bool carrier_ldpc = false;      // carrier-LDPC interleave applied
        bool current_group_full_anchor = false; // following DATA group starts chirp+LTS
    };

    // Parse a BURST_HEADER payload (§14.17). The receiver decodes the data group
    // that follows from THESE declared params, not from local config.
    BurstHeaderInfo getBurstHeaderInfo() const {
        BurstHeaderInfo info;
        namespace bh = layout::burst_header;
        info.group_size = payload[bh::kGroupSize];
        info.cw_per_frame = payload[bh::kCwPerFrame];
        info.modulation = static_cast<Modulation>(payload[bh::kModulation]);
        info.code_rate = static_cast<CodeRate>(payload[bh::kCodeRate]);
        info.carrier_ldpc = (payload[bh::kFlags] & BURST_FLAG_CARRIER_LDPC) != 0;
        info.current_group_full_anchor =
            (payload[bh::kFlags] & BURST_FLAG_CURRENT_GROUP_FULL_ANCHOR) != 0;
        return info;
    }
};

// ============================================================================
// Data Frame (variable codewords)
// ============================================================================
struct DataFrame {
    static constexpr size_t HEADER_SIZE = 17;  // Before payload
    static constexpr size_t CRC_SIZE = 2;

    FrameType type = FrameType::DATA;
    uint8_t flags = Flags::VERSION_V2;
    uint16_t seq = 0;
    uint32_t src_hash = 0;  // 24-bit
    uint32_t dst_hash = 0;  // 24-bit
    uint8_t total_cw = 0;   // Total codewords for this frame
    uint16_t payload_len = 0;
    Bytes payload;

    // Factory methods
    static DataFrame makeData(const std::string& src, const std::string& dst,
                               uint16_t seq, const Bytes& data);
    static DataFrame makeData(const std::string& src, const std::string& dst,
                               uint16_t seq, const std::string& text);
    // Factory with explicit code rate (all codewords use same rate)
    static DataFrame makeData(const std::string& src, const std::string& dst,
                               uint16_t seq, const Bytes& data, CodeRate rate);
    static DataFrame makeData(const std::string& src, const std::string& dst,
                               uint16_t seq, const std::string& text, CodeRate rate);

    // Calculate number of codewords needed (assumes R1/4 for all)
    static uint8_t calculateCodewords(size_t payload_size);
    // Calculate with explicit rate (all codewords use same rate)
    static uint8_t calculateCodewords(size_t payload_size, CodeRate rate);

    // Serialize to bytes (will be split into codewords by encoder)
    // Returns: header + payload + frame_crc
    Bytes serialize() const;

    // Deserialize from reassembled codewords
    static std::optional<DataFrame> deserialize(ByteSpan data);

    // Get payload as text
    std::string payloadAsText() const;
};

// ============================================================================
// Connect Frame (for ham-compliant callsign identification)
// ============================================================================
// Uses DATA frame structure, carrying the SENDER's full callsign: each station identifies
// itself in its own handshake frame (CONNECT: the initiator, CONNECT_ACK: the responder). The
// destination is addressed by dst_hash only — the receiver knows its own callsign — so the
// frame does not repeat it (it would be display-only and cost a whole codeword).
//
// Payload format (layout::connect):
// ┌────────────┬──────┬──────┬─────┬──────┬─────┬────────┬────────┐
// │ SRC_CALL   │ CAPS │ WFMOD│ MOD │ RATE │ SNR │ CW/RUNG│ RELEASE│
// │ 8B call64  │  1B  │  1B  │ 1B  │  1B  │ 1B  │   1B   │   1B   │  = 15 bytes payload
// └────────────┴──────┴──────┴─────┴──────┴─────┴────────┴────────┘
//
// CONNECT frame fields (dual meaning based on frame type):
//   - mode_capabilities: CONNECT = our supported waveform modes (bitmap)
//                        CONNECT_ACK = responder fading index (encoded, 0=unknown)
//   - negotiated_mode:   CONNECT = forced waveform (0xFF=AUTO)
//                        CONNECT_ACK = agreed waveform
//   - initial_modulation: CONNECT = forced modulation (0xFF=AUTO)
//                         CONNECT_ACK = agreed modulation
//   - initial_code_rate:  CONNECT = forced code rate (0xFF=AUTO)
//                         CONNECT_ACK = agreed code rate
//   - measured_snr:       CONNECT = unused (0)
//                         CONNECT_ACK = responder's measured SNR
//
// When forced values are set (not 0xFF), responder MUST use them.
// When AUTO (0xFF), responder chooses based on measured SNR.
//
// Total frame: 17B header + 15B payload + 2B CRC = 34 bytes, sent as a fixed
// kConnectFrameCodewords (2) R1/4 frame with frame-level interleaving (4.8 s of DBPSK airtime
// per handshake frame; a padded 4-codeword frame would take 8.3 s).
struct ConnectFrame {
    static constexpr size_t MAX_CALLSIGN_LEN = kMaxCallsignTextChars + 1;  // the text + NUL
    static constexpr size_t CALLSIGN_WIRE_BYTES = 8;                      // call64
    static constexpr size_t PAYLOAD_SIZE = 15;  // call64 8 + 1 + 1 + 1 + 1 + 1 + 1 (cw_count) + 1 (release)

    FrameType type = FrameType::CONNECT;
    uint8_t flags = Flags::VERSION_V2;
    uint16_t seq = 0;
    uint32_t src_hash = 0;  // For routing (24-bit)
    uint32_t dst_hash = 0;  // For routing (24-bit)

    char src_callsign[MAX_CALLSIGN_LEN] = {0};  // Full source callsign (the sender's ID)
    uint8_t mode_capabilities = 0;               // Supported waveform modes (CONNECT)
    uint8_t negotiated_mode = 0;                 // Forced/negotiated waveform (0xFF=AUTO)

    // Data mode fields - dual meaning based on frame type
    uint8_t initial_modulation = 0;              // Forced/agreed Modulation (0xFF=AUTO)
    uint8_t initial_code_rate = 0;               // Forced/agreed CodeRate (0xFF=AUTO)
    uint8_t measured_snr = 0;                    // CONNECT_ACK: measured SNR
    // Negotiated fixed-frame CW count.
    //   CONNECT:     initiator's forced CW count (0=AUTO, else 1..8)
    //   CONNECT_ACK: responder's chosen CW count (final agreed value, 1..8)
    // CONNECT_ACK cannot reuse mode_capabilities for PHY_MASK_V1 because that
    // byte carries the responder fading index. Its wire flag is bit 7 here.
    uint8_t data_frame_cw_count = 0;
    LadderRungId ladder_rung_id = LadderRungId::UNKNOWN;
    bool phy_mask_v1_capability = false;
    // The sender's transmit release in 10 ms units: how long its radio stays keyed (deaf) after
    // its audio ends - a VOX delay, or the PTT tail plus T/R switching. The peer waits this long
    // after the sender's audio before answering (INV-TX-RELEASE-001). 0 = no wait needed.
    uint8_t tx_release_10ms = 0;

    // Factory methods
    static ConnectFrame makeConnect(const std::string& src, const std::string& dst,
                                     uint8_t mode_caps, uint8_t forced_waveform,
                                     uint8_t forced_modulation = 0xFF,
                                     uint8_t forced_code_rate = 0xFF,
                                     uint8_t forced_cw_count = 0);
    static ConnectFrame makeConnectAck(const std::string& src, const std::string& dst,
                                        uint8_t neg_mode, Modulation init_mod, CodeRate init_rate,
                                        float snr_db, float fading_index,
                                        uint8_t cw_count,
                                        LadderRungId rung_id = LadderRungId::UNKNOWN);
    static ConnectFrame makeConnectNak(const std::string& src, const std::string& dst);

    // Hash-based factory (for responding when only hash is known, fills in our callsign)
    static ConnectFrame makeConnectAckByHash(const std::string& src, uint32_t dst_hash,
                                              uint8_t neg_mode, Modulation init_mod, CodeRate init_rate,
                                              float snr_db, float fading_index,
                                              uint8_t cw_count,
                                              LadderRungId rung_id = LadderRungId::UNKNOWN);
    static ConnectFrame makeConnectNakByHash(const std::string& src, uint32_t dst_hash);

    // Serialize to bytes (uses DATA frame format)
    Bytes serialize() const;

    // Deserialize from bytes
    static std::optional<ConnectFrame> deserialize(ByteSpan data);

    // Get the sender's callsign as a string
    std::string getSrcCallsign() const;
    // The sender's callsign, as is; one the codec cannot carry leaves it empty (never cut).
    void setSrcCallsign(const std::string& call);
};

bool hasPhyMaskV1Capability(const ConnectFrame& frame);
void setPhyMaskV1Capability(ConnectFrame& frame);

// ============================================================================
// NACK / SACK payload (ControlFrame::makeNack): a sequence number and a 32-bit bitmap
// ============================================================================
// No session sends a NACK or a SACK frame since 2026-12-10 (data ACKs are tone bursts); the
// layout stays for the frame codec and its tests.
struct NackPayload {
    uint16_t frame_seq;      // Which frame had errors
    uint32_t cw_bitmap;      // The SACK bitmap on an ACK; 0 on a frame NACK

    // Encode to 6 bytes (fits in control frame payload)
    void encode(uint8_t* out) const;

    // Decode from 6 bytes
    static NackPayload decode(const uint8_t* in);

    // Helper: check if codeword i failed
    bool isFailed(int i) const { return (cw_bitmap >> i) & 1; }
};

// The structs' sizes are the layouts above.
static_assert(ControlFrame::SIZE == layout::control::kBytes &&
                  ControlFrame::PAYLOAD_SIZE == layout::control::kPayloadBytes,
              "ControlFrame is the control layout");
static_assert(DataFrame::HEADER_SIZE == layout::header::kDataHeaderBytes && DataFrame::CRC_SIZE == 2,
              "DataFrame is the data header layout");
static_assert(ConnectFrame::PAYLOAD_SIZE == layout::connect::kPayloadBytes &&
                  ConnectFrame::CALLSIGN_WIRE_BYTES == kCallsign64Bytes,
              "ConnectFrame is the CONNECT payload layout");
static_assert(PHYMaskHeader::SIZE == layout::phy_mask::kBytes &&
                  PHYMaskHeader::SIZE == layout::control::kBytes,
              "a PHY mask header is one R1/4 codeword's 20 information bytes");
static_assert(PHYMaskHeader::DATA_CARRIER_COUNT < 64,
              "the PHY mask's carrier bitmap fits its 64-bit field");

// Parse header from first decoded codeword (20 bytes)
// Returns: (is_valid, total_codewords, frame_type, payload_length)
struct HeaderInfo {
    bool valid = false;
    bool is_control = false;     // true = control frame (1 CW), false = data frame
    FrameType type = FrameType::PROBE;
    uint8_t total_cw = 1;
    uint16_t payload_len = 0;
    uint16_t seq = 0;
    uint32_t src_hash = 0;
    uint32_t dst_hash = 0;
};
HeaderInfo parseHeader(const Bytes& first_codeword_data);

inline bool isOFDMBurstPadHeader(const HeaderInfo& header) {
    return header.valid && !header.is_control &&
           header.dst_hash == hashCallsign(kOFDMBurstPadCallsign);
}

inline bool isAddressedToCallsign(const HeaderInfo& header, const std::string& local_call) {
    if (local_call.empty()) {
        return true;
    }
    const uint32_t our_hash = hashCallsign(local_call);
    return header.dst_hash == our_hash || header.dst_hash == 0xFFFFFF;
}

// The identity every burst descriptor is sent with: both callsign hashes are hashCallsign("") on
// the air, so a receiver knows the descriptor's address bits before it decodes them
// (INV-DESC-KNOWN-001, protocol/frame_v2.hpp burstDescriptorKnownBits).
inline constexpr char kBurstDescriptorIdentity[] = "";

// The MC-DPSK CONNECT / CONNECT_ACK / CONNECT_NAK fixed frame: the smallest R1/4 codeword count
// that holds a ConnectFrame (2 x 20 bytes >= 34). Every handshake codeword costs 81 DBPSK symbols
// (1.73 s on the robust 8-carrier profile), so this count IS the handshake airtime.
inline constexpr int kConnectFrameCodewords = 2;
static_assert(DataFrame::HEADER_SIZE + ConnectFrame::PAYLOAD_SIZE + DataFrame::CRC_SIZE <=
                  static_cast<size_t>(kConnectFrameCodewords) * BYTES_PER_CODEWORD,
              "a ConnectFrame must fit its fixed R1/4 frame");
static_assert(DataFrame::HEADER_SIZE + ConnectFrame::PAYLOAD_SIZE + DataFrame::CRC_SIZE >
                  static_cast<size_t>(kConnectFrameCodewords - 1) * BYTES_PER_CODEWORD,
              "kConnectFrameCodewords is the smallest frame that holds a ConnectFrame");
// The CONNECT wire image: a handshake frame's bytes as a fixed frame of `codewords` codewords carries
// them. The v2 header's codeword count (byte 12) says `codewords`, and the header CRC (bytes 15-16,
// over 0-14) and the frame CRC (the last two bytes) are recomputed over it. ConnectFrame::serialize
// writes kConnectFrameCodewords, so the 2-codeword R1/4 frame passes unchanged and the one-codeword
// frames (16-FSK, FAST: kHandshakeMfskCodewords) are re-stamped. A frame shorter than a v2 header + CRC,
// or already carrying `codewords`, is returned as it is. The one builder of the patch: the encoder's
// CONNECT frame and handshake_mfsk::wireBytes both call it.
Bytes connectWireImage(const Bytes& frame_bytes, int codewords);
// The DISCONNECT's seq, echoed by its ACK. NOT unique on an ACK: a selective ACK carries its cumulative
// base, rx_base - 1, which is 0xFFFF while its receiver has nothing in order in the epoch (the session's
// first frame lost, SelectiveRepeatARQ::sendSack), and ARQ sequence numbers wrap through it. Tell the
// close's ACK from those by isDisconnectAck.
constexpr uint16_t DISCONNECT_SEQ = 0xFFFF;

// The close's acknowledgement: an ACK at DISCONNECT_SEQ as Connection::handleDisconnect builds it
// (makeCloseAck: Flags::STATION_ID, the sender's packed callsign). A selective ACK at base 0xFFFF
// echoes its base in payload bytes 0-1 (NackPayload::frame_seq = 0xFFFF) and carries no
// STATION_ID flag, so it is never one.
bool isDisconnectAck(const ControlFrame& frame);
// The callsign a control frame identifies its sender with (IDENT, or Flags::STATION_ID on a
// DISCONNECT / close ACK), checked against the frame's source hash; nullopt otherwise.
std::optional<std::string> stationIdOf(const ControlFrame& frame);
// A close transaction's frame on the wire: the DISCONNECT, or its ACK (isDisconnectAck). Read from the
// frame, never from the seq alone: a SACK at base 0xFFFF shares the close's header
// (BUG-TEARDOWN-ACK-SEQ-ONLY).
bool isDisconnectTeardownFrame(const Bytes& frame_data);
constexpr int FIXED_FRAME_OVERHEAD = DataFrame::HEADER_SIZE + DataFrame::CRC_SIZE;  // 17 + 2 = 19 bytes

} // namespace v2

// Bring v2 types into protocol namespace for convenience
using FrameType = v2::FrameType;
using ControlFrame = v2::ControlFrame;
using DataFrame = v2::DataFrame;

} // namespace protocol
} // namespace ultra

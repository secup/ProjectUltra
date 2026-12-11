// tone_burst_payload.hpp — packed payload + CRC-12 + (15,11) Hamming for
// the tone-burst ACK (PHY_ADAPTATION_DESIGN §15).

#pragma once

#include <cstdint>
#include <optional>
#include <vector>

namespace ultra {
namespace waveform {
namespace tone_burst_ack {

// ============================================================================
// ToneBurstAckPayload — semantic view of one tone-burst ACK
// ============================================================================

enum class AckType : uint8_t {
    Ack = 0,
    Nack = 1,
};

struct ToneBurstAckPayload {
    // group_seq: 6-bit (mod-64) cumulative ARQ identity for ordinary ACKs.
    // For the reserved WAITING-REBASE NACK voice it is instead a dedicated
    // per-connection voice-event identity used only to dedup cached RF copies.
    uint8_t group_seq = 0;

    // frame_mask: 16 bits (covers the wide coherent ARQ window), one per frame in
    // the group.
    //   bit i = 1 -> frame i delivered OK
    //   bit i = 0 -> frame i FAILED (sender should resend just this frame)
    // For a NACK, mask is the "still missing" mask (sender resends each 0 bit).
    uint16_t frame_mask = 0;

    // rate_hint: 3 bits. On an ACK, [rate_hint(3)|rung_cmd(2)] is the receiver
    // authority's absolute 5-bit rung word (Connection's SACK-emit lambda packs it,
    // onToneBurstAck reads it back); rate_hint holds the word's low 3 bits.
    uint8_t rate_hint = 0;

    AckType type = AckType::Ack;

    // drive_advisory: 2-bit software-ALC TX-drive feedback: 0=hold, 1=up (+0.5 dB), 2=down (-2 dB fast),
    // 3=reserved, read as hold (on a 500 Hz ACK: steady-hold, kDriveAdvisorySteadyHold). The
    // receiver sets it from its per-burst RX level verdict (LOW = chain-noise-limited for 2
    // consecutive bursts -> up; CLIPPED crest-factor signature -> down immediately). CRC-covered
    // on the wire.
    uint8_t drive_advisory = 0;

    // move_epoch: 2-bit ARQ move-epoch echo (BUG-ARQ-SEQ-COLLISION
    // structural fix): the receiver's
    // last-adopted epoch for the data direction being acked. The sender IGNORES
    // an ACK whose epoch != its current TX epoch (stale era — formed against a
    // pre-abort seq grid). Bits 40..41. CRC-covered since 2026-12-06 in the form under which
    // era 0 keeps its old CRC (tone_burst_constants.hpp layout comment; BUG-TONEACK-EPOCH-UNPROTECTED).
    uint8_t move_epoch = 0;

    // rung_cmd: 2 bits (42..43). On an ACK, the high 2 bits of the absolute rung
    // word (see rate_hint); on a NACK, kRungCmdReserved is the WAITING-REBASE voice.
    // CRC-covered (30-bit message span) — a corrupted command fails ACTIVE (a
    // wrong-rate burst), so it must be integrity-checked.
    uint8_t rung_cmd = 0;

    // Sanitize fields to their bit-widths. Returns true if all fields are
    // already within range (no truncation occurred).
    bool clampToWireWidths();
};

// ============================================================================
// Bit-level pack / unpack
// ============================================================================
//
// Layout (LSB first within each field, fields in ascending bit-order):
//   bits  0..5   group_seq
//   bits  6..21  frame_mask  (16 bits)
//   bits 22..24  rate_hint
//   bit  25      type (0=ACK, 1=NACK)
//   bits 26..37  crc12
//   bits 38..39  drive_advisory (software-ALC)
//   bits 40..41  move_epoch (ARQ move-epoch echo; CRC-covered since 2026-12-06, see constants header)
//   bits 42..43  rung_cmd (receiver rung command; CRC-covered under the production span)
//
// The CRC is computed over a 28-bit message: the 26 "useful" bits (bits 0..25)
// with the 2 drive-advisory bits appended above them, using CRC-12-CCITT
// (poly 0x80F, init 0xFFF); under the production span the message is 30 bits
// (rung_cmd appended as message bits 28..29 — kPayloadCrcMessageBitsCmd).
// move_epoch and the CRC domain are folded into the field too (tone_burst_payload.cpp,
// payloadCrc).
// The 44-bit payload is carried in a uint64_t. All offsets/widths come from
// tone_burst_constants.hpp (kBitOffset*/
// kPayload*Bits) — this comment is descriptive; the code reads the constants.
//
// STATELESSNESS: the CRC span is a PARAMETER of every pack/verify/codec entry
// point (`cover_rung_cmd`). The parameter-less overloads use the production
// span (the five rung-command bits covered, rungCmdCrcSpanEnabled); tests pass
// it explicitly.
//
// We use a 12-bit CRC (rather than 16) to keep the packet small: 12 bits at
// ~1 bit/symbol after 4-FSK + (15,11) Hamming means ~3-4 fewer symbols on
// air. CRC-12 still catches every error burst up to 12 bits and passes a random
// pattern with probability 2^-12 (99.98% caught) on our 30-bit message.

// CRC-span binding for the parameter-less overloads below: rungCmdCrcSpanEnabled()
// is always true (the receiver's absolute rung command is permanent).
bool rungCmdCrcSpanEnabled();

// CRC domain (12 bits, XORed into the payload CRC): which message family a burst belongs to. Data
// ACKs are domain 0 (bit-identical to the pre-domain wire); a tone CONNECT_ACK is
// connectAckCrcDomain(initiator, responder) (protocol/connect_ack_tone.hpp), so it verifies only for
// that call and never as a data ACK, nor a data ACK as it (2^-12 by accident).
inline constexpr uint16_t kDataAckCrcDomain = 0;

// Pack the kPayloadBits (44) raw payload bits (excluding Hamming) into a
// uint64_t (LSB-first). cover_rung_cmd selects the CRC message span
// (28 vs 30 bits); the parameter-less overload uses the production span (30).
uint64_t packPayload(const ToneBurstAckPayload& p, bool cover_rung_cmd, uint16_t crc_domain);
uint64_t packPayload(const ToneBurstAckPayload& p, bool cover_rung_cmd);
uint64_t packPayload(const ToneBurstAckPayload& p);

// Unpack a raw 44-bit payload back to fields. Does NOT validate the CRC;
// use verifyPayloadCRC() for that.
ToneBurstAckPayload unpackPayload(uint64_t raw);

// CRC-12-CCITT (poly 0x80F, init 0xFFF, refin/refout false, xorout 0).
// Computed over `bits` lowest-order bits of `value` (MSB-first into the
// CRC engine).
uint16_t crc12(uint32_t value, uint32_t bits);

// Verify the embedded CRC against the rest of the payload. Returns true if
// the CRC matches. cover_rung_cmd must match the packer's span (lockstep).
bool verifyPayloadCRC(uint64_t raw, bool cover_rung_cmd, uint16_t crc_domain);
bool verifyPayloadCRC(uint64_t raw, bool cover_rung_cmd);
bool verifyPayloadCRC(uint64_t raw);

// ============================================================================
// (15, 11) Hamming codec
// ============================================================================
//
// Per-block: take 11 info bits, append 4 parity bits, total 15 coded bits.
// We do NOT use the extended SECDED variant (which would add a 16th parity
// bit). For our packet size, the gain from SECDED is modest and costs an
// extra coded bit per block (4 bits, 2 symbols per ACK).
//
// Encoding scheme (systematic, standard textbook):
//   Bit positions 1..15 (1-indexed):
//     pos 1, 2, 4, 8 = parity bits (cover overlapping bit subsets)
//     pos 3, 5, 6, 7, 9, 10, 11, 12, 13, 14, 15 = info bits 0..10
//   Parity i covers all positions whose bit i is set:
//     p1 covers positions {1, 3, 5, 7, 9, 11, 13, 15}
//     p2 covers positions {2, 3, 6, 7, 10, 11, 14, 15}
//     p4 covers positions {4, 5, 6, 7, 12, 13, 14, 15}
//     p8 covers positions {8, 9, 10, 11, 12, 13, 14, 15}
//
// Decoder: compute syndrome (4 bits). If 0, no error. If non-zero, the
// syndrome (read as binary) is the 1-indexed bit position to flip.

// Encode 11 info bits into 15 coded bits. info_bits must be < (1<<11).
// Returns coded bits in bits 0..14 of the uint16_t.
uint16_t hammingEncode15_11(uint16_t info_bits);

// Decode 15 received bits to 11 info bits, correcting up to 1 bit error.
// Sets `corrected_errors` to the number of bits corrected (0 or 1).
// Two-bit errors mis-correct silently (this is the (15,11) limit; the
// outer CRC catches them).
uint16_t hammingDecode15_11(uint16_t coded_bits, int& corrected_errors);

// ============================================================================
// Full packet encode/decode (payload <-> dibits ready for 4-FSK modulation)
// ============================================================================

// Encode a full ToneBurstAckPayload to a sequence of dibits (2-bit values
// 0..3) representing 4-FSK tone indices for the PAYLOAD portion of the
// burst. Length = kPayloadSymbols. Does NOT include the Costas prefix
// (the encoder prepends that). The explicit-span overload exists for tests;
// production uses the parameter-less one (production span).
std::vector<uint8_t> encodePayloadDibits(const ToneBurstAckPayload& p,
                                         bool cover_rung_cmd, uint16_t crc_domain);
std::vector<uint8_t> encodePayloadDibits(const ToneBurstAckPayload& p,
                                         bool cover_rung_cmd);
std::vector<uint8_t> encodePayloadDibits(const ToneBurstAckPayload& p);

// Decode payload dibits back to a ToneBurstAckPayload. Returns std::nullopt
// if the CRC fails after Hamming correction.
struct PayloadDecodeStats {
    int hamming_corrected_blocks = 0;   // count of blocks where Hamming corrected 1 bit
    bool crc_ok = false;
};
std::optional<ToneBurstAckPayload> decodePayloadDibits(
    const std::vector<uint8_t>& dibits, PayloadDecodeStats& stats,
    bool cover_rung_cmd, uint16_t crc_domain);
std::optional<ToneBurstAckPayload> decodePayloadDibits(
    const std::vector<uint8_t>& dibits, PayloadDecodeStats& stats,
    bool cover_rung_cmd);
std::optional<ToneBurstAckPayload> decodePayloadDibits(
    const std::vector<uint8_t>& dibits, PayloadDecodeStats& stats);

// ============================================================================
// Costas pattern helpers
// ============================================================================

// Build the full on-air dibit sequence: [COSTAS] [PAYLOAD]. Length =
// kTotalSymbols. This is what the modulator consumes.
std::vector<uint8_t> buildOnAirDibits(const ToneBurstAckPayload& p);
std::vector<uint8_t> buildOnAirDibits(const ToneBurstAckPayload& p, uint16_t crc_domain);

}  // namespace tone_burst_ack
}  // namespace waveform
}  // namespace ultra

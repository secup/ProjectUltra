#pragma once
// The tone-burst ACK payload on the air: its 44-bit layout, its CRC-12 span and domain, the
// drive-advisory and rung-command codes, and the pack / unpack / verify of the packed payload
// (PHY_ADAPTATION_DESIGN §15). The (15,11) Hamming code, the 4-FSK dibits and the Costas prefix
// that put it on the air: waveform/tone_burst_ack/ (tone_burst_payload.hpp, tone_burst_constants.hpp).
//
// Part of the wire home (src/wire/, ARCHITECTURE_PLAN Layer 4): every byte and bit layout on the
// air lives in src/wire/, with static_asserts on its sizes and offsets.

#include <cstdint>

namespace ultra {
namespace waveform {
namespace tone_burst_ack {

// ============================================================================
// Payload layout
// ============================================================================
//
// Payload (packed into 44 bits — the full 4-block Hamming info capacity):
//   bits  0..5   group_seq (6 bits, mod-64 sequence number)
//   bits  6..21  frame_mask (16 bits, 1 = frame OK, 0 = frame FAIL) — 16 bits so a coherent
//                high-throughput window (16 frames) is fully SACK-addressable (see
//                connection_policy kToneBurstAckWindowCapFrames)
//   bits 22..24  rate_hint (3 bits; on an ACK, the low 3 bits of the receiver's absolute
//                rung word, see rung_cmd)
//   bit  25      type (0 = ACK, 1 = NACK; receiver always emits a burst)
//   bits 26..37  crc12 (CRC-12 over the 26 useful bits, the 2 drive-advisory bits and the
//                2 rung_cmd bits = 30 message bits under the production span, with move_epoch
//                and the CRC domain folded in; see kPayloadCrcMessageBitsCmd below)
//   bits 38..39  drive_advisory (software-ALC TX-drive feedback:
//                0 = hold, 1 = up (+0.5 dB), 2 = down (-2 dB), 3 = reserved, read as hold
//                (on a 500 Hz ACK: steady-hold, kDriveAdvisorySteadyHold below).
//                Receiver-derived from the per-burst RX level verdict — see
//                BUG-QAM16-RIG-LEVEL-BUDGET / ULTRA_SOFTWARE_ALC.)
//   bits 40..41  move_epoch (2 bits, BUG-ARQ-SEQ-COLLISION structural fix): the
//                receiver's last-adopted ARQ move-epoch echoed back so a stale-era ACK
//                can never retire re-gridded seqs.
//                CRC-COVERED since 2026-12-06 (BUG-TONEACK-EPOCH-UNPROTECTED): appended as the
//                CRC message's two highest bits, in a form under which an epoch-0 ACK keeps
//                its old CRC (tone_ack.cpp, payloadCrc). Before, Hamming alone
//                protected it, and a 2-bit error in block 3 mis-corrected onto the sender's
//                CURRENT era passed the CRC: a stale ACK then retired new-era seqs.
//   bits 42..43  rung_cmd (2 bits). On an ACK, rate_hint | rung_cmd << 3 is the receiver
//                authority's absolute 5-bit rung word; rung_cmd = 3 on a NACK is the
//                WAITING-REBASE voice. CRC-COVERED inside the message span: a corrupted
//                command fails ACTIVE (a wrong-rate burst) rather than SAFE (ignored),
//                so the CRC message is 30 bits (kPayloadCrcMessageBitsCmd;
//                rungCmdCrcSpanEnabled() is always true). The pack/verify entry points
//                take the span as an explicit parameter so the codec stays stateless.
//
// WIRE FORMAT: no version field on the tone-burst payload — both stations MUST run the
// same layout. A mixed-layout pair mis-parses every ACK -> CRC fail -> retx storm.

inline constexpr uint32_t kPayloadBits = 44;       // raw payload incl. CRC + move_epoch + rung_cmd
inline constexpr uint32_t kPayloadUsefulBits = 26; // bits before CRC (6+16+3+1)
inline constexpr uint32_t kPayloadGroupSeqBits = 6;
inline constexpr uint32_t kPayloadFrameMaskBits = 16;  // 16-frame SACK window
inline constexpr uint32_t kPayloadRateHintBits = 3;
inline constexpr uint32_t kPayloadTypeBits = 1;
inline constexpr uint32_t kPayloadCRCBits = 12;
inline constexpr uint32_t kPayloadDriveAdvisoryBits = 2;
inline constexpr uint32_t kPayloadMoveEpochBits = 2;
inline constexpr uint32_t kPayloadRungCmdBits = 2;
static_assert(kPayloadUsefulBits == kPayloadGroupSeqBits + kPayloadFrameMaskBits +
              kPayloadRateHintBits + kPayloadTypeBits, "payload bit layout mismatch");
static_assert(kPayloadBits == kPayloadUsefulBits + kPayloadCRCBits +
              kPayloadDriveAdvisoryBits + kPayloadMoveEpochBits + kPayloadRungCmdBits,
              "payload total mismatch");

// Bit-field offsets in the packed 44-bit payload (carried in a uint64_t).
inline constexpr uint32_t kBitOffsetGroupSeq = 0;
inline constexpr uint32_t kBitOffsetFrameMask = 6;
inline constexpr uint32_t kBitOffsetRateHint = 22;
inline constexpr uint32_t kBitOffsetType = 25;
inline constexpr uint32_t kBitOffsetCRC = 26;
inline constexpr uint32_t kBitOffsetDriveAdvisory = 38;
inline constexpr uint32_t kBitOffsetMoveEpoch = 40;
inline constexpr uint32_t kBitOffsetRungCmd = 42;
static_assert(kBitOffsetFrameMask == kBitOffsetGroupSeq + kPayloadGroupSeqBits &&
              kBitOffsetRateHint == kBitOffsetFrameMask + kPayloadFrameMaskBits &&
              kBitOffsetType == kBitOffsetRateHint + kPayloadRateHintBits &&
              kBitOffsetCRC == kBitOffsetType + kPayloadTypeBits &&
              kBitOffsetDriveAdvisory == kBitOffsetCRC + kPayloadCRCBits &&
              kBitOffsetMoveEpoch == kBitOffsetDriveAdvisory + kPayloadDriveAdvisoryBits &&
              kBitOffsetRungCmd == kBitOffsetMoveEpoch + kPayloadMoveEpochBits &&
              kPayloadBits == kBitOffsetRungCmd + kPayloadRungCmdBits,
              "payload bit offsets must tile the packed payload exactly");

// CRC message = the 26 useful bits with the 2 drive-advisory bits appended above
// them (LSB-first: message bit 26 = advisory bit 0, bit 27 = advisory bit 1). The
// advisory sits ABOVE the CRC field on the wire, so it cannot occupy contiguous
// message positions — pack/verify assemble this 28-bit message explicitly.
// The move_epoch bits (40..41) are appended above whichever span, as its two highest message
// bits, in the epoch-0-neutral form (tone_ack.cpp, payloadCrc).
// The rung_cmd bits (42..43) are appended as message bits 28..29 under the 30-bit span
// (kPayloadCrcMessageBitsCmd, the production span) — a corrupted command fails ACTIVE,
// so it must be CRC-checked.
inline constexpr uint32_t kPayloadCrcMessageBits =
    kPayloadUsefulBits + kPayloadDriveAdvisoryBits;  // 28 (span without rung_cmd)
inline constexpr uint32_t kPayloadCrcMessageBitsCmd =
    kPayloadCrcMessageBits + kPayloadRungCmdBits;    // 30 (production span)

// Drive-advisory wire values (software-ALC).
inline constexpr uint8_t kDriveAdvisoryHold = 0;
inline constexpr uint8_t kDriveAdvisoryUp = 1;    // receiver chain-noise-limited: raise drive
inline constexpr uint8_t kDriveAdvisoryDown = 2;  // receiver sees clip signature: drop drive
inline constexpr uint8_t kDriveAdvisoryReserved = 3;  // treat as hold
// The reserved value, on a 500 Hz ACK: HOLD, and the receiver's channel holds still
// (EvmRateSelector::steadyChannel: the incumbent constellation's frames steady over three groups, the
// last two clean). The sender may then omit its steady bursts' descriptor. Every receiver of the
// advisory treats it as hold.
inline constexpr uint8_t kDriveAdvisorySteadyHold = kDriveAdvisoryReserved;

// Rung-command wire values. On an ACK the 2 bits are the HIGH part of the absolute
// rung word (rate_hint | rung_cmd << 3, see the layout above); kRungCmdNone and
// kRungCmdDownHard name no production command (tests only).
inline constexpr uint8_t kRungCmdNone = 0;      // no command
inline constexpr uint8_t kRungCmdDownHard = 2;  // crater: sender's escape target
inline constexpr uint8_t kRungCmdReserved = 3;  // WAITING-REBASE voice on a NACK
// (BUG-UNANCHORED-SILENCE-ESCAPE): the unanchored receiver's only
// utterance during the move-epoch interregnum ack-silence — "alive, forward link
// works, the era-base frame keeps dying: resend it". NOT an ack: the sender
// consumes it whole in Connection::onToneBurstAck (no SACK parse, no rate-
// controller feed; zero-progress collapse evidence reset + standalone base
// resend via SelectiveRepeatARQ::expireBaseSlotTimerForRebase).

// The 5-bit rung word an ACK carries: rate_hint (its low 3 bits) | rung_cmd << 3 (RX authority,
// the MC-DPSK constellation command, the waveform follow).
inline constexpr uint32_t kRungWordBits = kPayloadRateHintBits + kPayloadRungCmdBits;  // 5
static_assert(kRungWordBits == 5, "the rung word is five bits");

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
    // era 0 keeps its old CRC (the layout comment above; BUG-TONEACK-EPOCH-UNPROTECTED).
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
// move_epoch and the CRC domain are folded into the field too (tone_ack.cpp,
// payloadCrc).
// The 44-bit payload is carried in a uint64_t. All offsets/widths come from the
// constants above (kBitOffset* / kPayload*Bits) — this comment is descriptive; the code
// reads the constants.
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
// connectAckCrcDomain(initiator, responder) (wire/connect_ack_tone.hpp), so it verifies only for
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

// The rung word of an ACK, and the payload fields that carry one.
inline uint8_t rungWordOf(const ToneBurstAckPayload& p) {
    return static_cast<uint8_t>((p.rate_hint & ((1u << kPayloadRateHintBits) - 1u)) |
                                ((p.rung_cmd & ((1u << kPayloadRungCmdBits) - 1u))
                                 << kPayloadRateHintBits));
}
inline void setRungWord(ToneBurstAckPayload& p, uint8_t word) {
    p.rate_hint = static_cast<uint8_t>(word & ((1u << kPayloadRateHintBits) - 1u));
    p.rung_cmd = static_cast<uint8_t>((word >> kPayloadRateHintBits) &
                                      ((1u << kPayloadRungCmdBits) - 1u));
}

}  // namespace tone_burst_ack
}  // namespace waveform
}  // namespace ultra

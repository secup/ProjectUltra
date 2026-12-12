// The tone-burst ACK payload - see tone_ack.hpp.
#include "wire/tone_ack.hpp"

namespace ultra {
namespace waveform {
namespace tone_burst_ack {

namespace {

// Extract `bits` bits starting at position `offset` (LSB-first) from `value`.
// 64-bit: the packed payload is 44 bits (kPayloadBits) — a uint32_t container
// would silently drop the CRC top bits and everything above them.
inline uint64_t getBits(uint64_t value, uint32_t offset, uint32_t bits) {
    const uint64_t mask = (bits >= 64) ? ~0ull : ((1ull << bits) - 1ull);
    return (value >> offset) & mask;
}

// Insert `bits` bits of `field` starting at position `offset` (LSB-first)
// into `value` (sets, does not clear other bits — caller must ensure target
// bits are 0).
inline uint64_t putBits(uint64_t value, uint32_t offset, uint32_t bits, uint64_t field) {
    const uint64_t mask = (bits >= 64) ? ~0ull : ((1ull << bits) - 1ull);
    return value | ((field & mask) << offset);
}

}  // namespace

// ============================================================================
// ToneBurstAckPayload
// ============================================================================

bool ToneBurstAckPayload::clampToWireWidths() {
    const uint8_t group_seq_max = (1u << kPayloadGroupSeqBits) - 1u;
    // frame_mask is 16 wire bits — the max must be computed in a
    // 16-bit-capable type (a uint8_t here would truncate to 0xFF and clamp
    // away the widened high byte).
    const uint16_t frame_mask_max =
        static_cast<uint16_t>((1u << kPayloadFrameMaskBits) - 1u);
    const uint8_t rate_hint_max = (1u << kPayloadRateHintBits) - 1u;
    const uint8_t drive_advisory_max = (1u << kPayloadDriveAdvisoryBits) - 1u;
    const uint8_t move_epoch_max = (1u << kPayloadMoveEpochBits) - 1u;
    const uint8_t rung_cmd_max = (1u << kPayloadRungCmdBits) - 1u;

    bool clean = true;
    if (group_seq > group_seq_max) { group_seq &= group_seq_max; clean = false; }
    if (frame_mask > frame_mask_max) { frame_mask &= frame_mask_max; clean = false; }
    if (rate_hint > rate_hint_max) { rate_hint &= rate_hint_max; clean = false; }
    if (drive_advisory > drive_advisory_max) {
        drive_advisory &= drive_advisory_max;
        clean = false;
    }
    if (move_epoch > move_epoch_max) {
        move_epoch &= move_epoch_max;
        clean = false;
    }
    if (rung_cmd > rung_cmd_max) {
        rung_cmd &= rung_cmd_max;
        clean = false;
    }
    return clean;
}

namespace {

// Assemble the CRC message: 26 useful bits (0..25) + the 2 drive-advisory
// bits appended as message bits 26..27; with cover_rung_cmd (the production
// span) the 2 rung_cmd bits are further appended as message bits
// 28..29. The advisory/command ride ABOVE the CRC field on the wire (bits
// 38..39 / 42..43), so the message is built explicitly rather than masked.
// Fits a uint32_t (max span kPayloadCrcMessageBitsCmd = 30), matching
// crc12()'s input width.
inline uint32_t crcMessage(uint64_t raw, bool cover_rung_cmd) {
    const uint32_t useful =
        static_cast<uint32_t>(raw & ((1ull << kPayloadUsefulBits) - 1ull));
    const uint32_t advisory = static_cast<uint32_t>(
        getBits(raw, kBitOffsetDriveAdvisory, kPayloadDriveAdvisoryBits));
    uint32_t msg = useful | (advisory << kPayloadUsefulBits);
    if (cover_rung_cmd) {
        const uint32_t rung = static_cast<uint32_t>(
            getBits(raw, kBitOffsetRungCmd, kPayloadRungCmdBits));
        msg |= rung << kPayloadCrcMessageBits;  // message bits 28..29
    }
    return msg;
}

inline uint32_t crcMessageBits(bool cover_rung_cmd) {
    return cover_rung_cmd ? kPayloadCrcMessageBitsCmd : kPayloadCrcMessageBits;
}

// The CRC register after `bits` message bits, MSB-first, from `init` (crc12's engine).
inline uint16_t crc12Register(uint64_t value, uint32_t bits, uint16_t init) {
    constexpr uint16_t kPoly = 0x80F;  // x^12 + x^11 + x^3 + x^2 + x + 1 (CRC-12-CCITT)
    constexpr uint16_t kCrcMask = 0xFFF;
    uint16_t crc = init;
    for (uint32_t i = bits; i > 0; --i) {
        const uint16_t input_bit = static_cast<uint16_t>((value >> (i - 1)) & 1u);
        const uint16_t top_bit = (crc >> 11) & 1u;
        crc = static_cast<uint16_t>((crc << 1) & kCrcMask);
        if (top_bit ^ input_bit) {
            crc ^= kPoly;
        }
    }
    return static_cast<uint16_t>(crc & kCrcMask);
}

// The payload's CRC field. The message is the span above with the 2 move-epoch bits appended as its
// two highest bits (BUG-TONEACK-EPOCH-UNPROTECTED: the epoch was the only field outside the CRC, and
// a Hamming mis-correction onto the sender's current era passed it). The CRC is linear: the epoch's
// contribution is the zero-init register of e(x) x^span, XORed onto the span's CRC. That is the
// CRC-12 of the widened message up to a constant (the register's init), so it detects every error
// pattern the widened CRC does; the constant is chosen so an epoch-0 ACK keeps its pre-coverage CRC
// (bit-identical on the wire), and only an ACK echoing era 1-3 changes. A changed epoch always
// changes the field: e(x) x^span is nonzero modulo the generator for e != 0 (x is invertible mod
// 0x80F, and e has degree < 12).
inline uint16_t payloadCrc(uint64_t raw, bool cover_rung_cmd, uint16_t crc_domain) {
    const uint32_t span = crcMessageBits(cover_rung_cmd);
    const uint64_t epoch = getBits(raw, kBitOffsetMoveEpoch, kPayloadMoveEpochBits);
    const uint16_t epoch_term =
        crc12Register(epoch << span, span + kPayloadMoveEpochBits, /*init=*/0);
    return static_cast<uint16_t>(
        (crc12(crcMessage(raw, cover_rung_cmd), span) ^ epoch_term ^ crc_domain) & 0xFFF);
}

}  // namespace

// The production codec: the receiver's absolute rung command (RX-AUTHORITY)
// reinterprets [rate_hint|rung_cmd] as one 5-bit word, so all five bits sit inside the
// CRC span (a corrupted command = a wrong-rate burst).
bool rungCmdCrcSpanEnabled() { return true; }

// ============================================================================
// Pack / unpack
// ============================================================================

uint64_t packPayload(const ToneBurstAckPayload& p, bool cover_rung_cmd, uint16_t crc_domain) {
    ToneBurstAckPayload sanitized = p;
    sanitized.clampToWireWidths();

    uint64_t raw = 0;
    raw = putBits(raw, kBitOffsetGroupSeq, kPayloadGroupSeqBits, sanitized.group_seq);
    raw = putBits(raw, kBitOffsetFrameMask, kPayloadFrameMaskBits, sanitized.frame_mask);
    raw = putBits(raw, kBitOffsetRateHint, kPayloadRateHintBits, sanitized.rate_hint);
    raw = putBits(raw, kBitOffsetType, kPayloadTypeBits,
                  static_cast<uint64_t>(sanitized.type));
    raw = putBits(raw, kBitOffsetDriveAdvisory, kPayloadDriveAdvisoryBits,
                  sanitized.drive_advisory);
    // move_epoch (bits 40..41): CRC-covered in both spans (payloadCrc).
    raw = putBits(raw, kBitOffsetMoveEpoch, kPayloadMoveEpochBits,
                  sanitized.move_epoch);
    // rung_cmd (bits 42..43) is CRC-covered only under the widened span
    // (cover_rung_cmd).
    raw = putBits(raw, kBitOffsetRungCmd, kPayloadRungCmdBits,
                  sanitized.rung_cmd);

    const uint16_t crc = payloadCrc(raw, cover_rung_cmd, crc_domain);
    raw = putBits(raw, kBitOffsetCRC, kPayloadCRCBits, crc);
    return raw;
}

uint64_t packPayload(const ToneBurstAckPayload& p, bool cover_rung_cmd) {
    return packPayload(p, cover_rung_cmd, kDataAckCrcDomain);
}

uint64_t packPayload(const ToneBurstAckPayload& p) {
    return packPayload(p, rungCmdCrcSpanEnabled());
}

ToneBurstAckPayload unpackPayload(uint64_t raw) {
    ToneBurstAckPayload p;
    p.group_seq = static_cast<uint8_t>(getBits(raw, kBitOffsetGroupSeq, kPayloadGroupSeqBits));
    p.frame_mask = static_cast<uint16_t>(getBits(raw, kBitOffsetFrameMask, kPayloadFrameMaskBits));
    p.rate_hint = static_cast<uint8_t>(getBits(raw, kBitOffsetRateHint, kPayloadRateHintBits));
    p.type = static_cast<AckType>(getBits(raw, kBitOffsetType, kPayloadTypeBits));
    p.drive_advisory = static_cast<uint8_t>(
        getBits(raw, kBitOffsetDriveAdvisory, kPayloadDriveAdvisoryBits));
    p.move_epoch = static_cast<uint8_t>(
        getBits(raw, kBitOffsetMoveEpoch, kPayloadMoveEpochBits));
    p.rung_cmd = static_cast<uint8_t>(
        getBits(raw, kBitOffsetRungCmd, kPayloadRungCmdBits));
    return p;
}

// ============================================================================
// CRC-12-CCITT (poly 0x80F, init 0xFFF)
// ============================================================================

uint16_t crc12(uint32_t value, uint32_t bits) {
    // Standard CRC-12-CCITT polynomial: x^12 + x^11 + x^3 + x^2 + x + 1
    // = 0x80F (without the implicit x^12 term), init 0xFFF, MSB-first.
    constexpr uint16_t kInit = 0xFFF;
    return crc12Register(value, bits, kInit);
}

bool verifyPayloadCRC(uint64_t raw, bool cover_rung_cmd) {
    return verifyPayloadCRC(raw, cover_rung_cmd, kDataAckCrcDomain);
}

bool verifyPayloadCRC(uint64_t raw, bool cover_rung_cmd, uint16_t crc_domain) {
    const uint16_t expected = payloadCrc(raw, cover_rung_cmd, crc_domain);
    const uint16_t observed = static_cast<uint16_t>(getBits(raw, kBitOffsetCRC, kPayloadCRCBits));
    return expected == observed;
}

bool verifyPayloadCRC(uint64_t raw) {
    return verifyPayloadCRC(raw, rungCmdCrcSpanEnabled());
}

}  // namespace tone_burst_ack
}  // namespace waveform
}  // namespace ultra

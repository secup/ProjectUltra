// tone_burst_payload.hpp — (15,11) Hamming and the 4-FSK dibits of the tone-burst ACK
// (PHY_ADAPTATION_DESIGN §15). The payload, its 44-bit layout and its CRC-12: wire/tone_ack.hpp.

#pragma once

#include "wire/tone_ack.hpp"

#include <cstdint>
#include <optional>
#include <vector>

namespace ultra {
namespace waveform {
namespace tone_burst_ack {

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

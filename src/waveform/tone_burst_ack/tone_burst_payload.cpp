// tone_burst_payload.cpp — (15,11) Hamming + payload encode/decode for the tone-burst ACK.
// Pack/unpack and the CRC-12: wire/tone_ack.cpp.

#include "tone_burst_payload.hpp"
#include "waveform/tone_burst_ack/tone_burst_constants.hpp"

#include <array>
#include <cassert>
#include <cstdlib>

namespace ultra {
namespace waveform {
namespace tone_burst_ack {

// ============================================================================
// (15, 11) Hamming codec
// ============================================================================

namespace {

// 1-indexed position of each info bit in the 15-bit codeword.
// Positions 1, 2, 4, 8 are parity; everything else is info.
//   info 0 -> pos  3
//   info 1 -> pos  5
//   info 2 -> pos  6
//   info 3 -> pos  7
//   info 4 -> pos  9
//   info 5 -> pos 10
//   info 6 -> pos 11
//   info 7 -> pos 12
//   info 8 -> pos 13
//   info 9 -> pos 14
//   info 10-> pos 15
constexpr std::array<uint8_t, kHammingInfoBitsPerBlock> kInfoPos = {{
    3, 5, 6, 7, 9, 10, 11, 12, 13, 14, 15
}};

}  // namespace

uint16_t hammingEncode15_11(uint16_t info_bits) {
    // Place info bits at their codeword positions (positions are 1-indexed;
    // we store the codeword in bits 0..14 corresponding to positions 1..15).
    uint16_t codeword = 0;
    for (uint32_t i = 0; i < kHammingInfoBitsPerBlock; ++i) {
        const uint32_t info_bit = (info_bits >> i) & 1u;
        const uint32_t pos = kInfoPos[i];  // 1..15
        codeword |= static_cast<uint16_t>(info_bit << (pos - 1));
    }
    // Compute the 4 parity bits.
    //   p1 at pos 1 covers positions with bit 0 set: 1,3,5,7,9,11,13,15
    //   p2 at pos 2 covers positions with bit 1 set: 2,3,6,7,10,11,14,15
    //   p4 at pos 4 covers positions with bit 2 set: 4,5,6,7,12,13,14,15
    //   p8 at pos 8 covers positions with bit 3 set: 8,9,10,11,12,13,14,15
    for (uint32_t p = 0; p < 4; ++p) {
        const uint32_t parity_pos_mask = 1u << p;  // 1, 2, 4, 8
        uint32_t parity = 0;
        for (uint32_t pos = 1; pos <= 15; ++pos) {
            if (pos == parity_pos_mask) continue;  // skip the parity bit itself
            if ((pos & parity_pos_mask) != 0) {
                parity ^= ((codeword >> (pos - 1)) & 1u);
            }
        }
        codeword |= static_cast<uint16_t>(parity << (parity_pos_mask - 1));
    }
    return static_cast<uint16_t>(codeword & 0x7FFF);  // 15 bits
}

uint16_t hammingDecode15_11(uint16_t coded_bits, int& corrected_errors) {
    corrected_errors = 0;
    uint16_t cw = static_cast<uint16_t>(coded_bits & 0x7FFF);

    // Compute syndrome (4 bits). Each parity bit's syndrome is XOR of all
    // positions covered by it (INCLUDING the parity bit itself, which is at
    // position == 1<<p — that XOR should give 0 if no error).
    uint32_t syndrome = 0;
    for (uint32_t p = 0; p < 4; ++p) {
        const uint32_t parity_pos_mask = 1u << p;
        uint32_t s = 0;
        for (uint32_t pos = 1; pos <= 15; ++pos) {
            if ((pos & parity_pos_mask) != 0) {
                s ^= ((cw >> (pos - 1)) & 1u);
            }
        }
        syndrome |= (s << p);
    }

    // Non-zero syndrome -> 1-indexed position of the bit error.
    if (syndrome != 0 && syndrome <= 15) {
        cw ^= static_cast<uint16_t>(1u << (syndrome - 1));
        corrected_errors = 1;
    }
    // Extract info bits from their codeword positions.
    uint16_t info = 0;
    for (uint32_t i = 0; i < kHammingInfoBitsPerBlock; ++i) {
        const uint32_t pos = kInfoPos[i];
        const uint32_t bit = (cw >> (pos - 1)) & 1u;
        info |= static_cast<uint16_t>(bit << i);
    }
    return info;
}

// ============================================================================
// Full payload encode/decode (44-bit packed payload <-> dibits)
// ============================================================================

namespace {

// Split a kHammingInfoBitsTotal-bit (zero-padded above kPayloadBits) info
// stream into kHammingNumBlocks blocks of 11 bits each (4 blocks / 44 bits).
std::array<uint16_t, kHammingNumBlocks> splitToHammingBlocks(uint64_t info) {
    std::array<uint16_t, kHammingNumBlocks> blocks{};
    for (uint32_t b = 0; b < kHammingNumBlocks; ++b) {
        blocks[b] = static_cast<uint16_t>(
            (info >> (b * kHammingInfoBitsPerBlock)) &
            ((1u << kHammingInfoBitsPerBlock) - 1u));
    }
    return blocks;
}

// Merge the 11-bit blocks back to a kHammingInfoBitsTotal-bit value (the top
// pad bits above kPayloadBits are dropped by the caller's payload mask).
uint64_t mergeFromHammingBlocks(const std::array<uint16_t, kHammingNumBlocks>& blocks) {
    uint64_t info = 0;
    for (uint32_t b = 0; b < kHammingNumBlocks; ++b) {
        info |= (static_cast<uint64_t>(blocks[b] &
                    ((1u << kHammingInfoBitsPerBlock) - 1u))
                    << (b * kHammingInfoBitsPerBlock));
    }
    return info;
}

// Convert the kHammingCodedBitsTotal (60) coded bits to kPayloadSymbols (30)
// dibits (4-FSK symbols, 2 bits each). 60 bits fill 30 dibits exactly; if the
// totals ever leave a remainder again, the last dibit's high bits are zero.
std::vector<uint8_t> codedBitsToDibits(uint64_t coded) {
    std::vector<uint8_t> dibits;
    dibits.reserve(kPayloadSymbols);
    for (uint32_t s = 0; s < kPayloadSymbols; ++s) {
        const uint32_t shift = s * kBitsPerSymbol;
        const uint8_t dibit = static_cast<uint8_t>((coded >> shift) & 0x3u);
        dibits.push_back(dibit);
    }
    return dibits;
}

uint64_t dibitsToCodedBits(const std::vector<uint8_t>& dibits) {
    uint64_t coded = 0;
    const size_t n = std::min<size_t>(dibits.size(), kPayloadSymbols);
    for (size_t s = 0; s < n; ++s) {
        coded |= (static_cast<uint64_t>(dibits[s] & 0x3u) << (s * kBitsPerSymbol));
    }
    return coded;
}

}  // namespace

std::vector<uint8_t> encodePayloadDibits(const ToneBurstAckPayload& p,
                                         bool cover_rung_cmd) {
    return encodePayloadDibits(p, cover_rung_cmd, kDataAckCrcDomain);
}

std::vector<uint8_t> encodePayloadDibits(const ToneBurstAckPayload& p,
                                         bool cover_rung_cmd, uint16_t crc_domain) {
    // 44-bit raw payload — exactly the 4-block Hamming info capacity
    // (kHammingInfoBitsTotal == kPayloadBits; no pad remains).
    const uint64_t info = packPayload(p, cover_rung_cmd, crc_domain);

    auto blocks = splitToHammingBlocks(info);
    uint64_t coded = 0;
    for (uint32_t b = 0; b < kHammingNumBlocks; ++b) {
        const uint16_t block_coded = hammingEncode15_11(blocks[b]);
        coded |= (static_cast<uint64_t>(block_coded &
                     ((1u << kHammingCodedBitsPerBlock) - 1u))
                     << (b * kHammingCodedBitsPerBlock));
    }
    return codedBitsToDibits(coded);
}

std::vector<uint8_t> encodePayloadDibits(const ToneBurstAckPayload& p) {
    return encodePayloadDibits(p, rungCmdCrcSpanEnabled());
}

std::optional<ToneBurstAckPayload> decodePayloadDibits(
    const std::vector<uint8_t>& dibits, PayloadDecodeStats& stats,
    bool cover_rung_cmd) {
    return decodePayloadDibits(dibits, stats, cover_rung_cmd, kDataAckCrcDomain);
}

std::optional<ToneBurstAckPayload> decodePayloadDibits(
    const std::vector<uint8_t>& dibits, PayloadDecodeStats& stats,
    bool cover_rung_cmd, uint16_t crc_domain) {
    stats.hamming_corrected_blocks = 0;
    stats.crc_ok = false;

    if (dibits.size() < kPayloadSymbols) {
        return std::nullopt;
    }

    const uint64_t coded = dibitsToCodedBits(dibits);

    std::array<uint16_t, kHammingNumBlocks> info_blocks{};
    for (uint32_t b = 0; b < kHammingNumBlocks; ++b) {
        const uint16_t block_coded = static_cast<uint16_t>(
            (coded >> (b * kHammingCodedBitsPerBlock)) &
            ((1u << kHammingCodedBitsPerBlock) - 1u));
        int corrected = 0;
        info_blocks[b] = hammingDecode15_11(block_coded, corrected);
        if (corrected > 0) ++stats.hamming_corrected_blocks;
    }

    const uint64_t info = mergeFromHammingBlocks(info_blocks);
    // Mask to the 44 payload bits (== the 4-block info capacity exactly).
    const uint64_t raw = info & ((1ull << kPayloadBits) - 1ull);

    if (!verifyPayloadCRC(raw, cover_rung_cmd, crc_domain)) {
        return std::nullopt;
    }
    stats.crc_ok = true;
    return unpackPayload(raw);
}

std::optional<ToneBurstAckPayload> decodePayloadDibits(
    const std::vector<uint8_t>& dibits, PayloadDecodeStats& stats) {
    return decodePayloadDibits(dibits, stats, rungCmdCrcSpanEnabled());
}

std::vector<uint8_t> buildOnAirDibits(const ToneBurstAckPayload& p) {
    return buildOnAirDibits(p, kDataAckCrcDomain);
}

std::vector<uint8_t> buildOnAirDibits(const ToneBurstAckPayload& p, uint16_t crc_domain) {
    std::vector<uint8_t> on_air;
    on_air.reserve(kTotalSymbols);
    // Costas prefix.
    for (uint8_t d : kCostasPattern) on_air.push_back(d);
    // Payload.
    auto payload = encodePayloadDibits(p, rungCmdCrcSpanEnabled(), crc_domain);
    on_air.insert(on_air.end(), payload.begin(), payload.end());
    assert(on_air.size() == kTotalSymbols);
    return on_air;
}

}  // namespace tone_burst_ack
}  // namespace waveform
}  // namespace ultra

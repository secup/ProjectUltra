// The compact DATA frame headers - see compact_frame.hpp.
#include "wire/compact_frame.hpp"

#include "wire/v2_frame.hpp"

namespace ultra {
namespace protocol {

namespace mcdpsk_frame {

uint32_t sessionCrcSeed(uint32_t src_hash, uint32_t dst_hash) {
    // SplitMix64 finalizer over the ordered pair: the two directions get unrelated seeds.
    uint64_t x = ((static_cast<uint64_t>(src_hash & 0xFFFFFFu)) << 24) |
                 static_cast<uint64_t>(dst_hash & 0xFFFFFFu);
    x += 0x9E3779B97F4A7C15ull;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
    x ^= x >> 31;
    const uint32_t seed = static_cast<uint32_t>(x ^ (x >> 32));
    return seed != 0 ? seed : 1u;
}

}  // namespace mcdpsk_frame

namespace ofdm_frame {

uint16_t headerCrc(const uint8_t* header, uint32_t seed) {
    return static_cast<uint16_t>(v2::ControlFrame::calculateCRC(header, layout::kHeaderCrc) ^
                                 (seed & 0xFFFFu));
}

uint8_t packPosition(const Position& pos) {
    if (!pos.known() || pos.count > 16) return kPositionUnknown;
    return static_cast<uint8_t>((pos.index << 4) | (pos.count - 1));
}

Position unpackPosition(uint8_t byte) {
    Position p;
    p.index = byte >> 4;
    p.count = (byte & 0x0F) + 1;
    if (!p.known()) return Position{};
    return p;
}

uint32_t sessionCrcSeed(uint32_t src_hash, uint32_t dst_hash) {
    // The MC-DPSK seed for the pair, mixed with a fixed OFDM constant: the two waveforms' frames
    // never verify as each other's (they also differ in length).
    return ofdmSeedOfMcDpskSeed(mcdpsk_frame::sessionCrcSeed(src_hash, dst_hash));
}

void writeHeader(uint8_t* block, uint8_t flags, uint16_t seq, uint8_t position, uint16_t length,
                 uint32_t seed) {
    block[layout::kFlags] = flags;
    block[layout::kSeq] = static_cast<uint8_t>(seq >> 8);
    block[layout::kSeq + 1] = static_cast<uint8_t>(seq & 0xFF);
    block[layout::kPosition] = position;
    block[layout::kLength] = static_cast<uint8_t>(length >> 8);
    block[layout::kLength + 1] = static_cast<uint8_t>(length & 0xFF);
    const uint16_t hcrc = headerCrc(block, seed);
    block[layout::kHeaderCrc] = static_cast<uint8_t>(hcrc >> 8);
    block[layout::kHeaderCrc + 1] = static_cast<uint8_t>(hcrc & 0xFF);
}

std::optional<Header> readHeader(const Bytes& info, uint32_t seed) {
    if (info.size() < kHeaderBytes) return std::nullopt;
    const uint16_t got =
        static_cast<uint16_t>((info[layout::kHeaderCrc] << 8) | info[layout::kHeaderCrc + 1]);
    if (headerCrc(info.data(), seed) != got) return std::nullopt;
    Header h;
    h.flags = info[layout::kFlags];
    h.seq = static_cast<uint16_t>((info[layout::kSeq] << 8) | info[layout::kSeq + 1]);
    h.position = unpackPosition(info[layout::kPosition]);
    h.length = static_cast<uint16_t>((info[layout::kLength] << 8) | info[layout::kLength + 1]);
    h.header_crc = got;
    return h;
}

}  // namespace ofdm_frame

}  // namespace protocol
}  // namespace ultra

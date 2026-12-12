#pragma once
// The compact DATA frame headers of a session (INV-MCDPSK-FRAME-001, INV-OFDM-FRAME-001): their
// byte layouts, the session CRC seeds that address them, and the OFDM header's position byte and
// header CRC. Why the frames are compact and how they are coded: protocol/mcdpsk_frame.hpp,
// protocol/ofdm_data_frame.hpp.
//
// Part of the wire home (src/wire/, ARCHITECTURE_PLAN Layer 4): every byte and bit layout on the
// air lives in src/wire/, with static_asserts on its sizes and offsets.

#include "ultra/types.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>

namespace ultra {
namespace protocol {

namespace mcdpsk_frame {

// The compact MC-DPSK DATA frame's information block: a 4-byte header, the payload, zero pad.
namespace layout {
inline constexpr size_t kFlags = 0;    // 1: the v2 flags byte, verbatim
inline constexpr size_t kSeq = 1;      // 2: big-endian
inline constexpr size_t kLength = 3;   // 1: payload length (a frame carries at most 255 bytes)
inline constexpr size_t kPayload = 4;  // the payload, then zero bytes to the block's end
static_assert(kSeq == kFlags + 1 && kLength == kSeq + 2 && kPayload == kLength + 1,
              "the compact MC-DPSK header's fields tile its 4 bytes");
}  // namespace layout
constexpr size_t kHeaderBytes = layout::kPayload;
static_assert(kHeaderBytes == 4, "the compact MC-DPSK header is 4 bytes");

// Writes the header into block[0, kHeaderBytes).
inline void writeHeader(uint8_t* block, uint8_t flags, uint16_t seq, uint8_t length) {
    block[layout::kFlags] = flags;
    block[layout::kSeq] = static_cast<uint8_t>(seq >> 8);
    block[layout::kSeq + 1] = static_cast<uint8_t>(seq & 0xFF);
    block[layout::kLength] = length;
}
inline uint16_t headerSeq(const uint8_t* block) {
    return static_cast<uint16_t>((block[layout::kSeq] << 8) | block[layout::kSeq + 1]);
}

// CRC seed for the direction src -> dst (24-bit callsign hashes); never 0.
uint32_t sessionCrcSeed(uint32_t src_hash, uint32_t dst_hash);

}  // namespace mcdpsk_frame

namespace ofdm_frame {

// The compact OFDM DATA frame's information block: an 8-byte header, the payload, the fixed-frame
// PRBS pad (v2::padFixedFrameInfo).
namespace layout {
inline constexpr size_t kFlags = 0;      // 1: the v2 flags byte, verbatim
inline constexpr size_t kSeq = 1;        // 2: big-endian
inline constexpr size_t kPosition = 3;   // 1: packPosition
inline constexpr size_t kLength = 4;     // 2: payload length, big-endian
inline constexpr size_t kHeaderCrc = 6;  // 2: CRC-16 over [0, kHeaderCrc) XOR the seed's low 16 bits
inline constexpr size_t kPayload = 8;
static_assert(kSeq == kFlags + 1 && kPosition == kSeq + 2 && kLength == kPosition + 1 &&
                  kHeaderCrc == kLength + 2 && kPayload == kHeaderCrc + 2,
              "the compact OFDM header's fields tile its 8 bytes");
}  // namespace layout
constexpr size_t kHeaderBytes = layout::kPayload;
static_assert(kHeaderBytes == 8, "the compact OFDM header is 8 bytes");

// The position byte: (index << 4) | (count - 1), this frame is number `index` of the `count` DATA
// frames (1..16) of its physical turn.
constexpr uint8_t kPositionUnknown = 0xF0;  // index 15 of a 1-frame turn: impossible

struct Position {
    int index = -1;  // 0-based index of this DATA frame in its physical turn
    int count = 0;   // DATA frames in the turn; 0 = not known
    bool known() const { return count > 0 && index >= 0 && index < count; }
};

uint8_t packPosition(const Position& pos);
Position unpackPosition(uint8_t byte);

// CRC seed for the direction src -> dst (24-bit callsign hashes); never 0, and distinct from the
// MC-DPSK compact frame's seed for the same pair.
uint32_t sessionCrcSeed(uint32_t src_hash, uint32_t dst_hash);
// The OFDM seed of the direction whose MC-DPSK seed (mcdpsk_frame::sessionCrcSeed) is `mcdpsk_seed`,
// and back: sessionCrcSeed is the MC-DPSK seed XOR this constant ("OFDM"). A monitor keeps every
// direction in the OFDM seed space, so one session's OFDM and MC-DPSK frames confirm each other
// (BUG-MONITOR-MCDPSK-NO-JOIN). The 0 -> 1 remap both seeds share makes the inverse ambiguous for
// one seed in 2^32.
inline constexpr uint32_t kOfdmSeedTweak = 0x4F46444Du;
inline uint32_t ofdmSeedOfMcDpskSeed(uint32_t mcdpsk_seed) {
    const uint32_t seed = mcdpsk_seed ^ kOfdmSeedTweak;
    return seed != 0 ? seed : 1u;
}
inline uint32_t mcDpskSeedOfOfdmSeed(uint32_t ofdm_seed) { return ofdm_seed ^ kOfdmSeedTweak; }

struct Header {
    uint8_t flags = 0;
    uint16_t seq = 0;
    Position position;
    uint16_t length = 0;
    uint16_t header_crc = 0;
};

// The header CRC of header bytes [0, layout::kHeaderCrc) under `seed`.
uint16_t headerCrc(const uint8_t* header, uint32_t seed);

// Writes the header (its CRC computed under `seed`) into block[0, kHeaderBytes).
void writeHeader(uint8_t* block, uint8_t flags, uint16_t seq, uint8_t position, uint16_t length,
                 uint32_t seed);

// The header of `info` when it is at least a header long and its CRC passes under `seed`; the
// payload length is NOT checked against a frame's capacity (ofdm_frame::parseHeaderWithSeed does).
std::optional<Header> readHeader(const Bytes& info, uint32_t seed);

}  // namespace ofdm_frame

}  // namespace protocol
}  // namespace ultra

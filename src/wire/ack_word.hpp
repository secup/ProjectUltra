#pragma once

// The tone ACK's block: the receiver's whole reply to a burst (which frames arrived, and the rung
// and drive level it commands next) in 32 content bits, whitened, then a CRC-24 seeded with the
// pair key: 7 bytes, 56 information bits, which fec's turbo code and phy's 16-FSK ACK carry. An
// ACK of another session, direction or version fails like noise.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "base/rung.hpp"

namespace ultra::wire {

inline constexpr std::size_t kAckContentBytes = 4;
inline constexpr std::size_t kAckCrcBytes = 3;
inline constexpr std::size_t kAckBlockBytes = kAckContentBytes + kAckCrcBytes;

enum class AckType : std::uint8_t { Ack, Nack };

// The receiver's level verdict on the burst it heard: the sender keeps, raises or lowers its
// drive; SteadyHold also says the channel held steady, so the sender may omit its descriptor.
enum class DriveAdvice : std::uint8_t { Hold, Up, Down, SteadyHold };

struct AckWord {
    AckType type;
    std::uint8_t group;        // the burst's sequence number, 0..63
    std::uint16_t frame_mask;  // bit i: frame i of the burst arrived
    RungCode rung;             // the rung the receiver commands; kNoRung keeps the current one
    DriveAdvice drive;
    std::uint8_t move_epoch;  // 0..3
    friend constexpr bool operator==(const AckWord&, const AckWord&) = default;
};

// CRC-24 (polynomial 0x864CFB, initial value 0xB704CE, not reflected, no final XOR): "123456789"
// gives 0x21CF02.
std::uint32_t crc24(std::span<const std::uint8_t> bytes);

// The block of a word. `key` is pairKey(the ACK's sender, the burst's sender); its low 24 bits
// seed the CRC.
std::array<std::uint8_t, kAckBlockBytes> sealAck(const AckWord& word, std::uint32_t key);

// Whether a candidate block is an ACK sealed with `key`. Its signature fits fec's InfoCheck, with
// `key` (a const std::uint32_t*) as the context.
bool ackAccepts(std::span<const std::uint8_t> block, const void* key);

// The word of an accepted block; nullopt when it commands a rung the catalog does not hold.
std::optional<AckWord> openAck(std::span<const std::uint8_t, kAckBlockBytes> block);

}  // namespace ultra::wire

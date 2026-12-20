#pragma once

// The tone ACK's block: the receiver's whole reply to a burst (which frames arrived, and the rung
// and drive level it commands next) in 32 content bits, whitened, then a CRC-24 seeded with the
// call's ACK key: 7 bytes, 56 information bits, which fec's turbo code and phy's 16-FSK ACK carry.
// An ACK of another call (even between the same stations), direction or version fails like noise.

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

// Close: the receiver ended the call (its operator hung up): the sender's transfer ends and its
// Disconnect confirms. A receiver is heard only in its ACK turn, so its teardown rides there,
// timed as an ACK (docs/design/link.md, The tone ACK).
enum class AckType : std::uint8_t { Ack, Close };

// The receiver's level verdict on the burst it heard: the sender keeps, raises or lowers its
// drive; SteadyHold also says the channel held steady, so the sender may omit its descriptor.
enum class DriveAdvice : std::uint8_t { Hold, Up, Down, SteadyHold };

struct AckWord {
    AckType type;
    // Cumulative (docs/design/link.md): the low 6 bits of the next seq the receiver expects, and
    // bit i: it holds seq next + i (bit 0 never set: next is the first seq not held, so the wire
    // carries next_short there). The word is the receiver's whole state.
    std::uint8_t group;
    std::uint16_t frame_mask;
    RungCode rung;  // the rung the receiver commands; kNoRung keeps the current one
    DriveAdvice drive;
    std::uint8_t move_epoch;  // 0..3
    // The receiver can find the next burst without its anchor (link.md, The anchor): the sender
    // may omit it. Only the latest decoded ACK's flag counts; a lost ACK keeps the anchor.
    bool anchor_optional = false;
    // Names the next burst's anchor Short, where one is sent (a request: wire.md, Chirp length
    // requests). It rides in the frame mask's bit 0.
    bool next_short = false;
    friend constexpr bool operator==(const AckWord&, const AckWord&) = default;
};

// CRC-24 (polynomial 0x864CFB, initial value 0xB704CE, not reflected, no final XOR): "123456789"
// gives 0x21CF02.
std::uint32_t crc24(std::span<const std::uint8_t> bytes);

// The key that seeds a call's ACKs: pairKey(the ACK's sender, the burst's sender) mixed with the
// call's seq (its Connect's, which the ConnectAck echoes and a new call renews). Two calls between
// the same stations share a pair key, so the pair key alone would let an earlier call's ACK pass
// in a later one with no chance collision at all; group and epoch restart. With the call in the
// key, an earlier call's ACK fails like noise (2^-24) when its seq differs. A seq that recurs gives
// back the same key: session draws seqs from the run's seed (wire.md, Tone ACK block). A domain tag
// keeps the key apart from every frame's.
std::uint32_t ackKey(std::uint32_t pair_key, std::uint16_t call_seq);

// The block of a word. `key` is the call's ackKey; its low 24 bits seed the CRC.
std::array<std::uint8_t, kAckBlockBytes> sealAck(const AckWord& word, std::uint32_t key);

// Whether a candidate block is an ACK sealed with `key`. Its signature fits fec's InfoCheck, with
// `key` (a const std::uint32_t*) as the context.
bool ackAccepts(std::span<const std::uint8_t> block, const void* key);

// The word of an accepted block; nullopt when it commands a rung the catalog does not hold.
std::optional<AckWord> openAck(std::span<const std::uint8_t, kAckBlockBytes> block);

}  // namespace ultra::wire

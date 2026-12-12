#pragma once

// The tone ACK's content: 44 information bits, a 12-bit CRC among them, coded as four (15, 11)
// Hamming blocks into 60 bits (30 symbols of 4-FSK; the tones are phy's). It is the receiver's
// whole reply to a burst: which frames arrived, and the rung and drive level it commands next.
// No address rides it: it answers the burst that just ended, inside that burst's turn.

#include <array>
#include <cstdint>
#include <optional>

#include "wire/frames.hpp"

namespace ultra::wire {

inline constexpr int kAckInfoBits = 44;
inline constexpr int kAckCodedBits = 60;

enum class AckType : std::uint8_t { Ack, Nack };

// The receiver's level verdict on the burst it heard: the sender keeps, raises or lowers its
// drive; SteadyHold also says the channel held steady, so the sender may omit its descriptor.
enum class DriveAdvice : std::uint8_t { Hold, Up, Down, SteadyHold };

struct AckWord {
    AckType type;
    std::uint8_t group;        // the burst's sequence number, 6 bits
    std::uint16_t frame_mask;  // bit i: frame i of the burst arrived
    RungCode rung;             // the rung the receiver commands; 0 keeps the current one
    DriveAdvice drive;
    std::uint8_t move_epoch;  // the window's move epoch, 2 bits
};

// The 60 coded bits of a word, one bit per element, in air order. The CRC covers every field and
// is seeded with kWireVersion.
std::array<std::uint8_t, kAckCodedBits> encodeAck(const AckWord& word);

// A word from 60 hard decisions: each Hamming block corrects one error, then the CRC must hold.
std::optional<AckWord> decodeAck(const std::array<std::uint8_t, kAckCodedBits>& bits);

}  // namespace ultra::wire

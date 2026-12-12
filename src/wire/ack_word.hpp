#pragma once

// The tone ACK's content: 44 information bits, a 12-bit CRC among them, coded as four (15, 11)
// Hamming blocks into 60 bits (30 symbols of 4-FSK; the tones are phy's). It is the receiver's
// whole reply to a burst: which frames arrived, and the rung and drive level it commands next.
// Its CRC is seeded with the pair key, so an ACK of another session fails like noise.

#include <array>
#include <cstdint>
#include <optional>
#include <span>

#include "wire/rung_code.hpp"

namespace ultra::wire {

inline constexpr int kAckInfoBits = 44;
inline constexpr int kAckCodedBits = 60;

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
};

// The 60 coded bits of a word (one bit per element, air order). `key` is pairKey(the ACK's sender,
// the burst's sender).
std::array<std::uint8_t, kAckCodedBits> encodeAck(const AckWord& word, std::uint32_t key);

// A word from 60 soft bits (log-likelihood ratios, positive = 0, any uniform scale). Each Hamming
// block is decoded by maximum likelihood over its 2048 codewords; then the CRC must hold for `key`.
std::optional<AckWord> decodeAck(std::span<const float, kAckCodedBits> llrs, std::uint32_t key);

}  // namespace ultra::wire

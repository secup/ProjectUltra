#pragma once

// The field widths several frames share (wire.md): one definition each, read by every module that
// packs, checks or counts in them.

#include <cstddef>
#include <cstdint>

namespace ultra::wire {

// A descriptor's or re-cut's window base: the low kWindowBaseBits bits of the sender's seq.
inline constexpr unsigned kWindowBaseBits = 13;
inline constexpr std::uint16_t kWindowBaseMask = (1U << kWindowBaseBits) - 1U;

// The move epoch a descriptor, data frame and ACK carry: kEpochBits bits, counted modulo kEpochs.
inline constexpr unsigned kEpochBits = 2;
inline constexpr std::uint8_t kEpochs = 1U << kEpochBits;

// The ACK's frame mask: one bit per seq from the receiver's next, so no window is wider.
inline constexpr unsigned kAckMaskBits = 16;

// The ACK's rung field: every catalog code fits it (ack_word.cpp asserts it), and the bit above it
// is the ACK's anchor_optional.
inline constexpr unsigned kAckRungBits = 4;

// The unit a frame's air is counted in (Descriptor, ModeChange and ShortConnect codewords).
inline constexpr std::size_t kCodewordAirBits = 648;

// A deaf-after travels in whole kDeafTickMs ticks, one byte, rounded up; a signature carries its
// class, kDeafClassTicks ticks each, rounded up too: never a promise of an earlier reply.
inline constexpr std::uint16_t kDeafTickMs = 10;
inline constexpr std::uint8_t kDeafClassTicks = 17;
// The longest deaf-after a frame carries: the byte's 255 ticks.
inline constexpr std::uint16_t kMaxDeafMs = 255 * kDeafTickMs;

}  // namespace ultra::wire

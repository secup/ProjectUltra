#pragma once

// The constituent code: an 8-state recursive systematic convolutional encoder, feedback
// 1 + D^2 + D^3 (13 octal), parity 1 + D + D^3 (15 octal). State s = (s1 << 2) | (s2 << 1) | s3,
// s1 the newest. The input u = s2 ^ s3 zeroes the feedback, so three such steps terminate the
// trellis in state 0.

#include <array>
#include <cstddef>
#include <cstdint>

namespace ultra::fec {

inline constexpr int kStates = 8;
inline constexpr std::size_t kTerminationSteps = 3;

struct Trellis {
    std::array<std::array<std::uint8_t, 2>, kStates> next;    // next[s][u]
    std::array<std::array<std::uint8_t, 2>, kStates> parity;  // parity[s][u]
    std::array<std::uint8_t, kStates> tail_input;             // the terminating input in state s
};

constexpr Trellis makeTrellis() {
    Trellis t{};
    for (int s = 0; s < kStates; ++s) {
        const int s1 = (s >> 2) & 1;
        const int s2 = (s >> 1) & 1;
        const int s3 = s & 1;
        for (int u = 0; u < 2; ++u) {
            const int feedback = u ^ s2 ^ s3;
            t.parity[s][u] = static_cast<std::uint8_t>(feedback ^ s1 ^ s3);
            t.next[s][u] = static_cast<std::uint8_t>((feedback << 2) | (s1 << 1) | s2);
        }
        t.tail_input[s] = static_cast<std::uint8_t>(s2 ^ s3);
    }
    return t;
}

inline constexpr Trellis kTrellis = makeTrellis();

}  // namespace ultra::fec

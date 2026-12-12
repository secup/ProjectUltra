#pragma once

// A rung as the air carries it: 5 bits. 0 is no rung, 1..31 index the rung catalog, which gives a
// code its waveform, modulation, code rate and codewords. The catalog is base's; wire carries the
// index only.

#include <cstdint>

namespace ultra::wire {

struct RungCode {
    std::uint8_t value;  // 0..31
    friend bool operator==(RungCode, RungCode) = default;
};

inline constexpr RungCode kNoRung{0};
inline constexpr std::uint8_t kMaxRungCode = 31;

}  // namespace ultra::wire

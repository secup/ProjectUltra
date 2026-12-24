#pragma once

// A short call's signatures select the codes of frames 3 and 4 (docs/design/rate.md, The
// short call's codes). The first DATA rung comes from the connect pick on frame 3's chirp.

#include <cstddef>
#include <span>

#include "base/band.hpp"

namespace ultra::rate {

// A code the short call's next frame may take (wire's ControlCode table, as numbers: rate sees
// neither wire nor fec).
struct CodeOption {
    std::size_t info_bits;
    std::size_t air_bits;
};

// What a signature's bit information must exceed a code's rate by for that code to be named: the
// turbo code's finite-length gap, 0.18 (both short-call control codes decode 99 % at bit
// information 0.18 above their rate on calibrated BPSK LLRs: 160/224 at 0.895, 160/336 at 0.65),
// plus the 196-bit reading's spread, 1.645 / (2 sqrt(196)) = 0.06 (docs/design/rate.md, The short
// call's codes).
inline constexpr double kShortCodeGap = 0.24;

// The code a station names for its peer's next short-call frame (an answer names frame 3's; a
// caller, in frame 3, names frame 4's), read from the frame it just heard (the signature): the
// index of the shortest option whose rate plus kShortCodeGap the reading's bit information
// reaches; the most robust option (the lowest rate) when none does. Every spread air bit carries
// the same energy, so the signature's reading is the next frame's. At 500 Hz always the most
// robust: the band fades as one, so no reading speaks for a frame seconds later, and the 0.7 s a
// shorter one saves does not pay for its losses (docs/design/rate.md, The short call's codes).
std::size_t shortControlCode(Band band, double bit_information,
                             std::span<const CodeOption> options);

}  // namespace ultra::rate

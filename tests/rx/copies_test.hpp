#pragma once

// Members' soft bits and held copies without a burst: what test_member_copies.cpp and
// test_open_copies.cpp share.

#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "rx/member_copies.hpp"
#include "rx/stream_span.hpp"

namespace ultra::rx::copies_test {

inline constexpr RungCode kRung{5};
// Slot `k` of a burst of members side by side.
constexpr StreamSpan slot(SampleTime k) {
    constexpr SampleTime kMember = 4800;
    return {.start = k * kMember, .end = (k + 1) * kMember};
}

inline constexpr StreamSpan kFirst = slot(0);  // a member's air, and its resend's
inline constexpr StreamSpan kAgain = slot(20);

// +-`level` soft bits, their signs a codeword's stand-in drawn from `word`; every `wrong`-th one
// against it.
inline std::vector<float> softWord(std::uint32_t word, float level, std::size_t wrong) {
    std::vector<float> llrs(2592);
    std::uint32_t state = word;
    for (std::size_t i = 0; i < llrs.size(); ++i) {
        state = state * 1664525U + 1013904223U;
        const float bit = (state >> 31U) != 0 ? -level : level;
        llrs[i] = i % wrong == wrong - 1 ? -bit : bit;
    }
    return llrs;
}

inline BurstCopies failing(const MemberCopies& call, std::vector<float> llrs,
                           FrameCut cut = {kRung, {}}, StreamSpan air = kFirst) {
    BurstCopies burst(call, cut);
    burst.begin(air);
    burst.failed(std::move(llrs));
    return burst;
}

// The receptions a member heard at `air` decodes from: 1, its own, when it joins none.
inline std::size_t copiesJoined(const MemberCopies& call, FrameCut cut, std::span<const float> llrs,
                                StreamSpan air = kAgain) {
    BurstCopies burst(call, cut);
    burst.begin(air);
    return burst.join(llrs).value_or(JoinedMember{}).copies;
}

inline bool joins(const MemberCopies& call, FrameCut cut, std::span<const float> llrs) {
    return copiesJoined(call, cut, llrs) > 1;
}

}  // namespace ultra::rx::copies_test

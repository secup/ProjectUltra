#pragma once

// One scale for the whole ladder (docs/design/rate.md, The crossing and the connect pick): each
// rung's full rate, the robust and the OFDM controllers' alike, so a crossing compares like with
// like.

#include <array>
#include <cstddef>

#include "base/rung.hpp"

namespace ultra::rate {

inline constexpr std::size_t kLadderRungs = kRungs.size();

// A rung's place on the ladder, its index in kRungs (slowest first); kLadderRungs for a code the
// catalog does not hold.
constexpr std::size_t ladderIndex(RungCode rung) {
    for (std::size_t i = 0; i < kLadderRungs; ++i)
        if (kRungs[i].code == rung) return i;
    return kLadderRungs;
}

// Each rung's full rate in kRungs order: file bytes per second of channel time when every frame
// decodes, over one turn with the call's directional deaf-afters. The engine's to give (its
// fullRate), the same table to both controllers, the connect pick and the short call's.
using LadderRate = std::array<double, kLadderRungs>;

// The table of `rate_of(code)` over the catalog's rungs.
template <class RateOf>
constexpr LadderRate ladderOf(const RateOf& rate_of) {
    LadderRate rates{};
    for (std::size_t i = 0; i < kLadderRungs; ++i)
        rates[i] = rate_of(kRungs[i].code);
    return rates;
}

}  // namespace ultra::rate

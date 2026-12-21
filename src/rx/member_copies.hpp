#pragma once

// The soft bits of DATA members that failed, kept for their resends (docs/design/rx.md, An OFDM
// member's copies). While the rung stays, a frame sent again is the same codeword, so the copies'
// LLRs add: two receptions decode as one at their summed SNR, and on fading as one that saw both
// channels. Which frame a member holds is not known before it decodes: a copy is found by its own
// soft bits (sameCodeword) and the CRC judges the join. A re-cut frame is another codeword and
// matches nothing.

#include <cstddef>
#include <deque>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"

namespace ultra::rx {

class MemberCopies {
   public:
    // Three bursts of the longest window: what a sender may still have in flight unheard.
    static constexpr std::size_t kCapacity = 39;

    // `llrs`, a member read at `rung`, plus every held copy that reads as its codeword; nullopt
    // when none does.
    std::optional<std::vector<float>> join(RungCode rung, std::span<const float> llrs) const;
    // Holds a failed member's soft bits, the oldest dropped past kCapacity.
    void hold(RungCode rung, std::vector<float> llrs);
    // The frame `llrs` reads as has decoded: its copies are done.
    void release(RungCode rung, std::span<const float> llrs);
    std::size_t size() const { return held_.size(); }

   private:
    struct Held {
        RungCode rung;
        std::vector<float> llrs;
    };
    static bool isCopy(const Held& held, RungCode rung, std::span<const float> llrs);

    std::deque<Held> held_;  // oldest first
};

}  // namespace ultra::rx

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
#include <utility>
#include <vector>

#include "base/rung.hpp"

namespace ultra::rx {

// A member's soft bits plus its copies'.
struct JoinedMember {
    std::vector<float> llrs;
    std::size_t copies = 1;  // the receptions added, the member's own included
};

class MemberCopies;

// One reading of one burst: joins on the call's held copies and on its own failed members (a tail
// repeats its frames within a burst), and keeps what it read to itself. A burst can be read under
// two hypotheses at once, and the same samples held twice would later count as two receptions: only
// the reading that won is handed to MemberCopies::close.
class BurstCopies {
   public:
    // Borrowed: the call's, which outlives the burst.
    explicit BurstCopies(const MemberCopies& call) : call_(&call) {}

    // `llrs`, a member read at `rung`, plus every copy that reads as its codeword; nullopt when
    // none does.
    std::optional<JoinedMember> join(RungCode rung, std::span<const float> llrs) const;
    // A member's soft bits, refused.
    void failed(std::vector<float> llrs) { failed_.push_back(std::move(llrs)); }
    // A member decoded as `codeword` (codewordLlrs), its code's frames alike as `related` says
    // (relatedAgreement).
    void decoded(std::vector<float> codeword, double related) {
        decoded_.push_back({.llrs = std::move(codeword), .related = related});
    }

   private:
    friend class MemberCopies;
    struct Codeword {
        std::vector<float> llrs;
        double related;
    };

    const MemberCopies* call_;
    std::vector<std::vector<float>> failed_;
    std::vector<Codeword> decoded_;
};

// The call's held copies on one path.
class MemberCopies {
   public:
    // Three bursts of the longest window: what a sender may still have in flight unheard.
    static constexpr std::size_t kCapacity = 39;

    // A burst read at `rung` is over: holds its failed members, then drops the copies proven to be
    // a frame it decoded (provenSameCodeword: what is dropped is gone). `proven`: its descriptor or
    // a member decoded. Such a burst has re-cut every frame in flight to its rung, so the other
    // rungs' copies are done, and it ages the rest: a copy goes at the kMaxSends-th proven burst
    // from its own, inclusive (every burst carries every unacknowledged frame), or
    // CopyCombiner::kHoldDecodes decoded frames later, before its seq can come round again.
    void close(RungCode rung, bool proven, BurstCopies burst);
    std::size_t size() const { return held_.size(); }

   private:
    friend class BurstCopies;
    struct Held {
        RungCode rung;
        std::vector<float> llrs;
        std::size_t bursts_then;   // bursts_ when held
        std::size_t decoded_then;  // decoded_ when held
    };

    std::deque<Held> held_;    // oldest first
    std::size_t bursts_ = 0;   // proven bursts closed
    std::size_t decoded_ = 0;  // members decoded
};

}  // namespace ultra::rx

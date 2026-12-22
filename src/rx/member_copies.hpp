#pragma once

// The soft bits of DATA members that failed, kept for their resends (docs/design/rx.md, An OFDM
// member's copies). While the rung stays, a frame sent again is the same codeword, so the copies'
// LLRs add: two receptions decode as one at their summed SNR, and on fading as one that saw both
// channels. Which frame a member holds is not known before it decodes: a copy is found by its own
// soft bits (sameCodeword) and the CRC judges the join. A re-cut frame is another codeword and
// matches nothing.

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "rx/copy_combiner.hpp"

namespace ultra::rx {

// A member's soft bits plus its copies'.
struct JoinedMember {
    std::vector<float> llrs;
    std::size_t copies = 1;  // the receptions added, the member's own included
};

// What a burst's frames were cut as. A frame is the same codeword in two bursts only at one rung
// and within one move epoch (link.md: every re-cut takes a new one).
struct FrameCut {
    RungCode rung;
    std::optional<std::uint8_t> epoch;  // the descriptor's; none when it was lost
};

// A failed member kept: its soft bits, and their signs for the codeword tests.
struct HeldMember {
    explicit HeldMember(std::vector<float> soft_bits) : llrs(std::move(soft_bits)), signs(llrs) {}

    std::vector<float> llrs;
    SoftSigns signs;
};

class MemberCopies;

// One reading of one burst: joins on the call's held copies and on its own failed members (a tail
// repeats its frames within a burst), and keeps what it read to itself. A burst can be read under
// two hypotheses at once, and the same samples held twice would later count as two receptions: only
// the reading that won is handed to MemberCopies::close. Every comparison is made as its member is
// decided, at most one a held copy, so closing compares nothing.
class BurstCopies {
   public:
    // Borrowed: the call's, which outlives the burst.
    BurstCopies(const MemberCopies& call, FrameCut cut);

    // `llrs`, a member, plus every copy that reads as its codeword; nullopt when none does.
    std::optional<JoinedMember> join(std::span<const float> llrs) const;
    // A member's soft bits, refused.
    void failed(std::vector<float> llrs);
    // A member decoded as `codeword` (codewordLlrs), its code's frames alike as `related` says
    // (relatedAgreement): the copies proven to be it (provenSameCodeword) are done.
    void decoded(std::span<const float> codeword, double related);

   private:
    friend class MemberCopies;
    struct Codeword {
        SoftSigns signs;
        double related;
    };

    const MemberCopies* call_;
    FrameCut cut_;
    std::size_t cleared_;  // the call's clears when the reading began
    std::vector<HeldMember> failed_;
    std::vector<Codeword> decoded_;
    std::vector<std::size_t> done_;  // the call's copies a decoded member was
};

// The call's held copies on one path.
class MemberCopies {
   public:
    // Three bursts of the longest window: what a sender may still have in flight unheard.
    static constexpr std::size_t kCapacity = 39;

    // A burst is over: holds its failed members and drops the copies its decoded ones were.
    // `proven`: its descriptor or a member decoded. Such a burst has re-cut every frame in flight
    // to its own cut, so the copies of any other are done, and once it names its epoch so are those
    // whose epoch was never heard. It ages the rest: a copy goes at the kMaxSends-th proven burst
    // from its own, inclusive (every burst carries every unacknowledged frame), or
    // CopyCombiner::kHoldDecodes decoded frames later, before its seq can come round again.
    void close(bool proven, BurstCopies burst);
    // The sender's DATA came on another waveform: every frame in flight was re-cut, an open
    // reading's among them. A monitor hears two senders and drops both ends' copies on purpose:
    // that only costs it join attempts.
    void clear();
    std::size_t size() const { return held_.size(); }

   private:
    friend class BurstCopies;
    struct Held {
        std::size_t id;
        FrameCut cut;
        HeldMember member;
        std::size_t bursts_then;   // bursts_ when held
        std::size_t decoded_then;  // decoded_ when held
    };

    std::deque<Held> held_;  // oldest first
    std::size_t next_id_ = 0;
    std::size_t cleared_ = 0;  // clears
    std::size_t bursts_ = 0;   // proven bursts closed
    std::size_t decoded_ = 0;  // members decoded
};

}  // namespace ultra::rx

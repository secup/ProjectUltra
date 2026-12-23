#pragma once

// The soft bits of DATA members that failed, kept for their resends (docs/design/rx.md, An OFDM
// member's copies). While the rung stays, a frame sent again is the same codeword, so the copies'
// LLRs add: two receptions decode as one at their summed SNR, and on fading as one that saw both
// channels. Which frame a member holds is not known before it decodes: a copy is found by its own
// soft bits (sameMember) and the CRC judges the join. A re-cut frame is another codeword and
// matches nothing.

#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "rx/copy_combiner.hpp"
#include "rx/stream_span.hpp"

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
    HeldMember(std::vector<float> soft_bits, StreamSpan heard)
        : llrs(std::move(soft_bits)), signs(llrs), air(heard) {}

    std::vector<float> llrs;
    SoftSigns signs;
    StreamSpan air;  // where it was heard: one stretch of air is one reception, however often read
};

class MemberCopies;

// One reading of one burst: joins on the call's held copies and on its own failed members (a tail
// repeats its frames within a burst), and keeps what it read to itself. A burst can be read under
// two hypotheses at once, so a join takes one reception from a stretch of air, whoever read it. The
// reading that won is handed to MemberCopies::close, and one read to its end that still waits for
// its verdict offers its copies meanwhile (MemberCopies::offer). Every comparison
// is made as its member is decided, at most one a held copy, so closing compares nothing.
class BurstCopies {
   public:
    // Borrowed: the call's, which outlives the burst.
    BurstCopies(const MemberCopies& call, FrameCut cut);
    // One reading, one object: what it offered lasts as long as it does.
    BurstCopies(BurstCopies&&) = default;
    BurstCopies& operator=(BurstCopies&&) = default;
    BurstCopies(const BurstCopies&) = delete;
    BurstCopies& operator=(const BurstCopies&) = delete;
    ~BurstCopies() = default;

    // The next member read, and where it stands.
    void begin(StreamSpan air) { air_ = air; }
    // `llrs`, the member, plus every copy that reads as its codeword; nullopt when none does.
    std::optional<JoinedMember> join(std::span<const float> llrs) const;
    // The member's soft bits, refused.
    void failed(std::vector<float> llrs);
    // A member decoded as `codeword` (codewordLlrs), its code's frames alike as `related` says
    // (relatedAgreement): the copies proven to be it (provenSameCodeword) are done.
    void decoded(std::span<const float> codeword, double related);

   private:
    friend class MemberCopies;
    struct Reading {};
    struct Codeword {
        SoftSigns signs;
        double related;
    };

    const MemberCopies* call_;
    FrameCut cut_;
    StreamSpan air_{};
    std::size_t cleared_;  // the call's clears when the reading began
    // This reading, for as long as it stands: what it offered goes with it.
    std::shared_ptr<const Reading> reading_ = std::make_shared<const Reading>();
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
    // from its own, inclusive (CopyCombiner::noteBurst's rule), or
    // CopyCombiner::kHoldDecodes decoded frames later, before its seq can come round again.
    void close(bool proven, BurstCopies burst);
    // A burst is read to its end with its verdict open: until a robust burst as long as the chirp
    // allows is ruled out, longer than a sender waits to send again. Holds its failed members
    // provisionally: close() confirms them, and they go if the reading is dropped instead.
    void offer(BurstCopies& burst);
    // The sender's DATA came on another waveform: every frame in flight was re-cut, an open
    // reading's among them. A monitor hears two senders and drops both ends' copies on purpose:
    // that only costs it join attempts.
    void clear();
    std::size_t size() const;

   private:
    friend class BurstCopies;
    using Provisional = std::weak_ptr<const BurstCopies::Reading>;
    struct Held {
        std::size_t id;
        FrameCut cut;
        HeldMember member;
        std::size_t bursts_then;                 // bursts_ when held
        std::size_t decoded_then;                // decoded_ when held
        std::optional<Provisional> provisional;  // none once confirmed
    };
    static bool confirmed(const Held& held) { return !held.provisional; }
    static bool withdrawn(const Held& held);  // its reading was dropped
    void hold(BurstCopies& burst, const std::optional<Provisional>& provisional);

    std::deque<Held> held_;  // oldest first
    std::size_t next_id_ = 0;
    std::size_t cleared_ = 0;  // clears
    std::size_t bursts_ = 0;   // proven bursts closed
    std::size_t decoded_ = 0;  // members decoded
};

}  // namespace ultra::rx

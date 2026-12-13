#pragma once

// The receiver's side of a rung change (docs/design/link.md, Rung changes): at most one command
// outstanding, repeated in every ACK until a member of this call decodes at the commanded rung.
// A burst's chirp mark (the parity of the sender's rung changes) names its likely rung before
// anything decodes, but a mark alone never retires the old rung: one misread or foreign chirp
// would otherwise leave every later retry, still at the old mark, unanswered (Codex on #123).

#include <functional>
#include <optional>
#include <utility>

#include "base/rung.hpp"
#include "base/sample_time.hpp"

namespace ultra::link {

// A burst's air length at a rung, from its chirp's start to the end of its audio (tx's length
// function for the rung's shape and W, peak control's tail included), in the counting
// station's samples: the sender's own, the receiver's through its clock ratio (rx's heard()).
using BurstLength = std::function<SampleTime(RungCode)>;

class RungCommander {
   public:
    // A call starts at `first` with mark 0.
    RungCommander(RungCode first, BurstLength length)
        : current_(first), length_(std::move(length)) {}

    // rate's choice for the next burst. Taken only when no command is outstanding and it differs
    // from the current rung; otherwise ignored (the outstanding one stands).
    void want(RungCode rung);

    // A found burst: its chirp's start and mark, and whether a member of this call decoded at the
    // rung the mark names. Returns the end its ACK keys from (link::replyNotBefore), or nullopt
    // when it is not answered (a mark no rung of this call can carry). A decoded member at the
    // commanded rung settles the command. With no member decoded while a command is outstanding,
    // the geometry is unproven: the ACK keys from the current rung's end when that is the later
    // one (a down step); on an up step there is no answer, since a sender that missed the command
    // is already retrying by the commanded rung's end.
    std::optional<SampleTime> burst(SampleTime chirp_start, bool mark, bool decoded);

    // The ACK's rung word: the outstanding command, or kNoRung.
    RungCode ackRung() const { return outstanding_.value_or(kNoRung); }
    RungCode current() const { return current_; }
    bool mark() const { return mark_; }

   private:
    RungCode current_;
    bool mark_ = false;
    std::optional<RungCode> outstanding_;
    BurstLength length_;
};

}  // namespace ultra::link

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

    // rate's choice for the next burst. Taken only when no command is outstanding, no adopted
    // down step awaits its confirming burst, and it differs from the current rung; otherwise
    // ignored (the outstanding one stands).
    void want(RungCode rung);

    // A found burst: its chirp's start and mark, and `decoded`: whether a DATA member of this
    // call (sealed with its data key) decoded at the shape of the rung the mark names. A control
    // frame under the chirp is not one: it proves nothing about the rung (Codex on #130).
    // Returns the end its ACK keys from (link::replyNotBefore): the mark names the burst's rung,
    // so its end (0 reversals in 3,905 found chirps, link.md), or nullopt for a flipped mark with
    // no command outstanding.
    // A decoded member at the commanded rung settles the command; a mark alone never does, except
    // a step nothing decoded at. An up step is commanded back to the settled rung. A down step is
    // adopted on the mark's word, the old rung kept as what a flip back names: the next burst at
    // the same mark confirms it and frees the command for a lower rung (Codex on the robust rate
    // controller: a fade past the commanded rung otherwise repeated it until the frame's sends ran
    // out); a flip back heals a misread and restores the command.
    std::optional<SampleTime> burst(SampleTime chirp_start, bool mark, bool decoded);

    // The ACK's rung word: the outstanding command, or kNoRung.
    RungCode ackRung() const { return outstanding_.value_or(kNoRung); }
    RungCode current() const { return current_; }
    bool mark() const { return mark_; }

   private:
    RungCode current_;
    bool mark_ = false;
    // An adopted down step's old rung, until a second burst at its mark confirms the switch.
    std::optional<RungCode> unconfirmed_from_;
    std::optional<RungCode> outstanding_;
    BurstLength length_;
};

}  // namespace ultra::link

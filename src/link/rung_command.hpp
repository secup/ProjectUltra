#pragma once

// The receiver's side of a rung change (docs/design/link.md, Rung changes): at most one command
// outstanding, repeated in every ACK until a burst's chirp mark shows the sender applied it. The
// mark names a burst's geometry before anything decodes: the current rung's (same mark) or the
// commanded one's (flipped).

#include <optional>

#include "base/rung.hpp"

namespace ultra::link {

class RungCommander {
   public:
    // A call starts at `first` with mark 0.
    explicit RungCommander(RungCode first) : current_(first) {}

    // rate's choice for the next burst. Taken only when no command is outstanding and it differs
    // from the current rung; otherwise ignored (the outstanding one stands).
    void want(RungCode rung);

    // The rung a found burst's chirp `mark` says it used: the current rung, or the commanded one
    // (which then becomes current, and the command is settled). nullopt for a mark no rung of this
    // call can carry: a misread or a stale sender, not answered.
    std::optional<RungCode> burst(bool mark);

    // The ACK's rung word: the outstanding command, or kNoRung.
    RungCode ackRung() const { return outstanding_.value_or(kNoRung); }
    RungCode current() const { return current_; }
    bool mark() const { return mark_; }

   private:
    RungCode current_;
    bool mark_ = false;
    std::optional<RungCode> outstanding_;
};

}  // namespace ultra::link

#include "link/rung_command.hpp"

namespace ultra::link {

void RungCommander::want(RungCode rung) {
    if (!outstanding_ && !unconfirmed_from_ && rung != kNoRung && rung != current_)
        outstanding_ = rung;
}

std::optional<SampleTime> RungCommander::burst(SampleTime chirp_start, bool mark, bool decoded) {
    const bool flipped = mark != mark_;
    if (!flipped) {
        unconfirmed_from_.reset();  // a second burst at an adopted down step's mark: confirmed
        return chirp_start + length_(current_);
    }
    if (unconfirmed_from_) {
        // A flip back from an adopted down step: that one mark was misread, and the sender never
        // left the old rung. The command it never applied stands again.
        outstanding_ = current_;
        current_ = *unconfirmed_from_;
        mark_ = mark;
        unconfirmed_from_.reset();
        return chirp_start + length_(current_);
    }
    if (!outstanding_) return std::nullopt;  // a flip nobody commanded: a misread or a stranger
    const RungCode named = *outstanding_;
    if (decoded) {  // a member of this call at the commanded rung: settled
        current_ = named;
        mark_ = mark;
        outstanding_.reset();
    } else if (named.value > current_.value) {
        // An up step the channel did not carry (codes run slowest first): take the sender's word
        // for its switch and command it back to the rung last settled, never a third (the mark's
        // parity tells two rungs apart). A misread self-heals: the sender's next burst, still at
        // the old rung, flips the mark back and settles there.
        outstanding_ = current_;
        current_ = named;
        mark_ = mark;
    } else {
        // A down step the channel did not carry either: a fade deeper than rate's one step. Take
        // the sender's word for its switch, keeping the old rung for a misread's flip back; once
        // a burst confirms the mark, rate may command lower. Commanding a third rung now would be
        // ambiguous: the mark's parity tells only two apart.
        unconfirmed_from_ = current_;
        current_ = named;
        mark_ = mark;
        outstanding_.reset();
    }
    return chirp_start + length_(named);
}

}  // namespace ultra::link

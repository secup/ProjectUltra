#include "link/rung_command.hpp"

namespace ultra::link {

void RungCommander::want(RungCode rung) {
    if (!outstanding_ && !provisional_ && rung != kNoRung && rung != current_) outstanding_ = rung;
}

std::optional<RungCode> RungCommander::rungFor(bool mark) const {
    if (mark == mark_) return current_;
    return outstanding_ ? outstanding_ : other_;
}

void RungCommander::follow(bool mark, RungCode rung) {
    const bool flipped = mark != mark_;
    if (flipped && provisional_ && other_ == rung) {
        // The provisional down step was a misread: the sender never left. Its command stands.
        outstanding_ = current_;
    } else if (flipped || outstanding_ == rung) {
        outstanding_.reset();  // carried, or overtaken by where the sender really is
    }
    if (flipped) other_ = current_;
    current_ = rung;
    mark_ = mark;
    provisional_ = false;
}

std::optional<SampleTime> RungCommander::burst(SampleTime chirp_start, bool mark,
                                               std::optional<RungCode> decoded_at) {
    if (decoded_at) {
        follow(mark, *decoded_at);
        return chirp_start + length_(current_);
    }
    const bool flipped = mark != mark_;
    if (!flipped) {
        provisional_ = false;  // a second burst at a provisional step's mark confirms it
        return chirp_start + length_(current_);
    }
    if (provisional_) {
        // A flip back from a provisional down step: that one mark was misread, and the sender
        // never left the old rung. The command it never applied stands again.
        outstanding_ = current_;
        std::swap(current_, *other_);
        mark_ = mark;
        provisional_ = false;
        return chirp_start + length_(current_);
    }
    if (!outstanding_) {
        // Nothing commanded: the rung last left (a misread, or a sender left behind), or nothing.
        if (!other_) return std::nullopt;
        return chirp_start + length_(*other_);
    }
    const RungCode named = *outstanding_;
    other_ = current_;
    if (named.value > current_.value) {
        // An up step the channel did not carry (codes run slowest first): take the sender's word
        // for its switch and command it back to the rung it left, never a third (the mark's
        // parity tells two rungs apart). A misread self-heals: the sender's next burst, still at
        // the old rung, flips the mark back and is that command applied.
        outstanding_ = current_;
    } else {
        // A down step the channel did not carry either: a fade deeper than rate's one step. Take
        // the sender's word, provisionally: once the next burst confirms the mark, rate may
        // command lower; a flip back instead heals a misread.
        outstanding_.reset();
        provisional_ = true;
    }
    current_ = named;
    mark_ = mark;
    return chirp_start + length_(named);
}

}  // namespace ultra::link

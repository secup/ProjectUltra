#include "link/rung_command.hpp"

#include <cassert>

namespace ultra::link {

void RungCommander::want(RungCode rung) {
    if (outstanding_ || provisional_ || rung == kNoRung || rung == current_) return;
    outstanding_ = rung;
    silent_.reset();
}

void RungCommander::adoptOnMark(bool mark, RungCode rung, std::optional<RungCode> restore) {
    other_ = current_;
    current_ = rung;
    mark_ = mark;
    provisional_ = true;
    restore_ = restore;
}

void RungCommander::flipBack(bool mark) {
    // A flip back from a provisional step: that one mark was misread, and the sender never left
    // the old rung. A command it never applied stands again; none was out for an adoption.
    outstanding_ = restore_;
    assert(other_.has_value());  // a provisional step keeps the rung it left
    if (other_) std::swap(current_, *other_);
    mark_ = mark;
    provisional_ = false;
}

std::optional<RungCode> RungCommander::rungFor(bool mark) const {
    if (mark == mark_) return current_;
    return outstanding_ ? outstanding_ : other_;
}

RungCode RungCommander::highestNamed() const {
    RungCode highest = kNoRung;
    for (const bool mark : {false, true})
        if (const std::optional<RungCode> rung = rungFor(mark); rung && rung->value > highest.value)
            highest = *rung;
    return highest;
}

void RungCommander::follow(bool mark, RungCode rung) {
    // The decoded shape names the rung, the observed mark its parity: kept as read, so a run of
    // correct marks re-aligns a parity earlier faults inverted. A predicted parity would lock an
    // inversion in; one misread here costs at most the sender's step-down.
    const bool flipped = mark != mark_;
    if (flipped && provisional_ && other_ == rung) {
        // The provisional step was a misread: the sender never left. A command it never applied
        // stands again, unless it only took back the up step now proven to carry.
        outstanding_ = silent_ == rung ? std::nullopt : restore_;
    } else if (flipped || rung != current_ || outstanding_ == rung || silent_ == rung) {
        // Carried, or overtaken by where the sender really is. A move shows as a flipped mark
        // between robust rungs and only as the rung itself between OFDM rungs, whose mark stays: a
        // command the sender missed before stepping down on its own is not repeated over the new
        // rung. A command back from a rung that brought nothing is withdrawn once it brings a
        // member: joined, two copies may carry where one did not, and rate decides from there.
        outstanding_.reset();
    }
    if (flipped) other_ = current_;
    current_ = rung;
    mark_ = mark;
    provisional_ = false;
    silent_.reset();
}

std::optional<SampleTime> RungCommander::burst(SampleTime chirp_start, bool mark,
                                               std::optional<RungCode> decoded_at) {
    if (decoded_at && *decoded_at != kNoRung) {
        follow(mark, *decoded_at);
        return chirp_start + length_(current_);
    }
    const bool flipped = mark != mark_;
    if (!flipped) {
        provisional_ = false;  // a second burst at a provisional step's mark confirms it
        return chirp_start + length_(current_);
    }
    if (provisional_) {
        flipBack(mark);
        return chirp_start + length_(current_);
    }
    if (!outstanding_) {
        // Nothing commanded: the sender is at the rung last left (left behind by misreads, or the
        // receiver's parity inverted), or the mark was misread. Taken on the mark's word,
        // provisionally, as a down step is: rate's next wish is then about the sender's real rung
        // (answered without moving, a sender at a rung that does not carry heard only empty ACKs).
        // A flip back restores the old rung, with no command.
        if (!other_) return std::nullopt;
        adoptOnMark(mark, *other_, std::nullopt);
        return chirp_start + length_(current_);
    }
    const RungCode named = *outstanding_;
    if (named.value > current_.value) {
        // An up step the channel did not carry (codes run slowest first): take the sender's word
        // for its switch and command it back to the rung it left, never a third (the mark's
        // parity tells two rungs apart). A misread self-heals: the sender's next burst, still at
        // the old rung, flips the mark back and is that command applied.
        outstanding_ = current_;
        silent_ = named;
        other_ = current_;
        current_ = named;
        mark_ = mark;
    } else {
        // A down step the channel did not carry either: a fade deeper than rate's one step. Take
        // the sender's word, provisionally: once the next burst confirms the mark, rate may
        // command lower; a flip back instead heals a misread, the command standing again.
        outstanding_.reset();
        adoptOnMark(mark, named, named);
    }
    return chirp_start + length_(named);
}

}  // namespace ultra::link

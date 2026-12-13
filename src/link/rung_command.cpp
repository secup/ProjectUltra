#include "link/rung_command.hpp"

#include <algorithm>

namespace ultra::link {

void RungCommander::want(RungCode rung) {
    if (!outstanding_ && rung != kNoRung && rung != current_) outstanding_ = rung;
}

std::optional<SampleTime> RungCommander::burst(SampleTime chirp_start, bool mark, bool decoded) {
    const bool flipped = mark != mark_;
    if (flipped && !outstanding_) return std::nullopt;
    if (!outstanding_) return chirp_start + length_(current_);
    const RungCode named = flipped ? *outstanding_ : current_;
    if (!decoded) {
        // Unproven: answer from the current rung's end only when it is the later one (a down
        // step). On an up step that end is the commanded rung's: a sender that missed the command
        // sent the shorter burst and is already retrying by then, so no answer (Mac on #123).
        if (length_(*outstanding_) > length_(current_)) return std::nullopt;
        return chirp_start + length_(current_);
    }
    if (flipped) {  // a member of this call at the commanded rung: the sender applied it
        current_ = named;
        mark_ = mark;
        outstanding_.reset();
    }
    return chirp_start + length_(named);
}

}  // namespace ultra::link

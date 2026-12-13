#include "link/rung_command.hpp"

namespace ultra::link {

void RungCommander::want(RungCode rung) {
    if (!outstanding_ && rung != kNoRung && rung != current_) outstanding_ = rung;
}

std::optional<SampleTime> RungCommander::burst(SampleTime chirp_start, bool mark, bool decoded) {
    const bool flipped = mark != mark_;
    if (!flipped) return chirp_start + length_(current_);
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
    }
    return chirp_start + length_(named);
}

}  // namespace ultra::link

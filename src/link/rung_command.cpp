#include "link/rung_command.hpp"

namespace ultra::link {

void RungCommander::want(RungCode rung) {
    if (!outstanding_ && rung != kNoRung && rung != current_) outstanding_ = rung;
}

std::optional<RungCode> RungCommander::burst(bool mark) {
    if (mark == mark_) return current_;
    if (!outstanding_) return std::nullopt;
    current_ = *outstanding_;
    outstanding_.reset();
    mark_ = mark;
    return current_;
}

}  // namespace ultra::link

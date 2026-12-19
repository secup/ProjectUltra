#include "engine/controller_side.hpp"

#include "rate/ofdm_controller.hpp"

namespace ultra::engine {

ControllerSide::ControllerSide(RungCode first) : ofdm_(isOfdm(first)) {}

SideChange ControllerSide::settle(RungCode rung, bool accepted) {
    const bool ofdm = isOfdm(rung);
    if (ofdm != ofdm_) return enter(rung, ofdm, accepted);
    SideChange change;
    if (!ofdm) {
        // A robust burst settled with the crossing still commanded: it did not happen.
        change.crossing_failed = change.retire_command = attempt_;
        attempt_ = false;
        return change;
    }
    if (!trial_) return change;
    ++trial_->settled;
    trial_->accepted = trial_->accepted || accepted;
    return heldIfWhole(change);
}

SideChange ControllerSide::enter(RungCode rung, bool ofdm, bool accepted) {
    SideChange change{.enter = rung};
    ofdm_ = ofdm;
    attempt_ = false;
    if (!ofdm) {
        // A drop back across before the OFDM side held: the crossing failed.
        change.crossing_failed = trial_.has_value();
        trial_.reset();
        return change;
    }
    trial_ = Trial{.settled = 1, .accepted = accepted};
    return heldIfWhole(change);
}

SideChange ControllerSide::heldIfWhole(SideChange change) {
    if (trial_ && trial_->settled >= rate::kOfdmWindowBursts && trial_->accepted) {
        change.crossing_held = true;
        trial_.reset();
    }
    return change;
}

void ControllerSide::commanded(RungCode outstanding) {
    // A flipped chirp alone can make link ask for the old rung. Only a settled burst
    // tells us whether the crossing happened.
    if (!ofdm_ && isOfdm(outstanding)) attempt_ = true;
}

}  // namespace ultra::engine

#include "app/tuning.hpp"

#include <cmath>

#include "app/words.hpp"

namespace ultra::app {

std::optional<Tuning> tuningOf(const CallStatus& call) {
    if (call.phase == CallPhase::Idle || !call.cfo_hz) return std::nullopt;
    return Tuning{.off_hz = *call.cfo_hz, .retune = std::abs(*call.cfo_hz) >= kRetuneFromHz};
}

std::string tuningText(const Tuning& tuning) {
    return numberText(tuning.off_hz, 1, true) +
           (tuning.retune ? " Hz off, retune" : " Hz off, corrected");
}

}  // namespace ultra::app

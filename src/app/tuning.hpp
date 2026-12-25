#pragma once

// How far off the contact's other station is tuned, and whether that needs the operator
// (docs/design/app.md, Tuning). Every frontend says it alike.

#include <optional>
#include <string>

#include "app/call_tracker.hpp"
#include "sync/chirp.hpp"

namespace ultra::app {

// The receiver finds a call up to sync::kMaxChirpCfoHz off, in either band. Past half of that the
// operator is asked to retune: either radio may then still move as far again.
inline constexpr double kRetuneFromHz = 0.5 * sync::kMaxChirpCfoHz;

struct Tuning {
    double off_hz;  // above 0: the other station is heard above this radio's frequency
    bool retune;
};

// By the newest decoded frame, whose offset the receiver removed. None: no contact, or nothing
// decoded in it yet.
std::optional<Tuning> tuningOf(const CallStatus& call);
// "+7.3 Hz off, corrected"; "+62.0 Hz off, retune", though that is corrected too.
std::string tuningText(const Tuning& tuning);

}  // namespace ultra::app

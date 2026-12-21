#pragma once

// Where rx reads a short chirp's frame (sync.md, Short chirps): at the prior its expectation names
// while that prior's bound is under the short chirp's own phantom bound, at the chirp's own
// estimate from there on (RobustReceiver::readShortAt). rate's short-chirp tables hold only below
// it (rate::shortChirpReadable).

#include "sync/chirp.hpp"

namespace ultra::rx {

// Whether a short chirp of `geometry` is read at a prior of bound `prior_bound_hz` (NaN: no).
constexpr bool readsShortAtPrior(double prior_bound_hz, const sync::ChirpGeometry& geometry) {
    return prior_bound_hz < sync::phantomBoundHz(geometry);
}

// The wideband short chirp's limit: 19.2 Hz (2400 Hz in 0.125 s over the 2 ms design delay).
inline constexpr double kWideShortPriorLimitHz = sync::phantomBoundHz(sync::kWideShortChirp);

}  // namespace ultra::rx

#pragma once

// The modem's only clock (docs/SPEC.md, standard 8): the number of samples the local sound card
// has delivered since the engine started. Positions, timers and deadlines are SampleTime; no
// modem, link or session code reads wall-clock time, so a simulated sound card reproduces a run
// exactly and may run faster than real time.

#include <cmath>
#include <cstdint>

#include "base/units.hpp"

namespace ultra {

using SampleTime = std::int64_t;

// The sample count nearest to a duration in seconds.
inline SampleTime samplesFromSeconds(double seconds) {
    return static_cast<SampleTime>(std::llround(seconds * kSampleRateHz));
}

inline double secondsFromSamples(SampleTime samples) {
    return static_cast<double>(samples) / kSampleRateHz;
}

}  // namespace ultra

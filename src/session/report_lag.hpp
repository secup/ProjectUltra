#pragma once

// The longest a station's chirp detector may take to report a short call (sync::ChirpDetector's
// report lag) and still leave the answer within the protocol's envelope (session.md, The short
// call). Every valid station's other answer costs fit the envelope less the analytic allowance it
// already charges, so the rule is station-independent: the report may pass the call's end by at
// most that allowance.

#include <cmath>

#include "base/sample_time.hpp"

namespace ultra::session {

// `call_samples` is the shortest call's nominal length from its detected start (tx's), shortened
// by the fastest plausible sender clock `max_clock_slope` (sync::ClockTracker::kMaxPlausibleSlope)
// and floored; `analytic_allowance` is the envelope's (engine::kAnalyticDelayBound). The engine
// checks the result with sync::ChirpDetector::reportLagWithin before it builds the detector.
inline SampleTime maxReportLag(SampleTime call_samples, double max_clock_slope,
                               SampleTime analytic_allowance) {
    const auto shortest = static_cast<SampleTime>(
        std::floor(static_cast<double>(call_samples) * (1.0 - max_clock_slope)));
    return shortest + analytic_allowance - 1;
}

}  // namespace ultra::session

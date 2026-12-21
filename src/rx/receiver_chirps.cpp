// The chirps the two detectors found become candidates (docs/design/rx.md; sync.md, Short
// chirps): a full chirp under whatever expectation is in force at its start, a short one only
// under one that names it.

#include <cassert>
#include <optional>
#include <utility>

#include "base/sample_time.hpp"
#include "rx/robust_receiver.hpp"
#include "rx/short_read.hpp"
#include "sync/cfo_tracker.hpp"
#include "sync/chirp.hpp"

namespace ultra::rx {

void RobustReceiver::takeChirps() {
    for (const sync::ChirpDetection& chirp : found_)
        takeChirp(chirp, sync::ChirpLength::Full);
    found_.clear();
    for (const sync::ChirpDetection& chirp : short_found_)
        takeChirp(chirp, sync::ChirpLength::Short);
    short_found_.clear();
    // Acceptances no future frame can start under: all but the last one in force by then.
    const SampleTime earliest = undetectedFrom();
    while (acceptances_.size() > 1 && acceptances_[1].from <= earliest)
        acceptances_.erase(acceptances_.begin());
}

// A chirp heads a candidate under the expectation in force at its start. A short one only where
// that expectation names it, read at its prior when that is the tighter bound: inside a call the
// short chirp's own reading strays up to four times as far as the full one's (sync.md). A short
// chirp found where nothing names it is dropped as it is found: an expectation set later never
// takes it (the engine names it when it sends the frame that names it, before any reply).
void RobustReceiver::takeChirp(const sync::ChirpDetection& chirp, sync::ChirpLength length) {
    const ScheduledAcceptance& in_force = acceptanceAt(chirp.start);
    Candidate candidate{.chirp = chirp,
                        .length = length,
                        .cfo_span_hz = sync::phantomBoundHz(geometryOf(length)),
                        .own_cfo_hz = chirp.cfo_hz,
                        .expected = in_force.expected,
                        .epoch = in_force.epoch,
                        .next_shape = 0,
                        .best = {},
                        .held = {},
                        .clock_significant = clock_.significant(),
                        .clock_ratio = clock_.ratio(),
                        .clock_span = clock_.ratioSpan()};
    if (length == sync::ChirpLength::Short && !readShortAt(candidate, in_force.expected)) return;
    candidates_.push_back(std::move(candidate));
    armBurst(candidates_.back(), in_force.ofdm);
}

bool RobustReceiver::readShortAt(Candidate& candidate, const Expectation& expected) const {
    const std::optional<sync::CfoPrior>& prior = expected.short_chirp;
    if (!prior) return false;
    const sync::ChirpGeometry& geometry = geometryOf(sync::ChirpLength::Short);
    const double own = sync::phantomBoundHz(geometry);
    const bool at_prior = readsShortAtPrior(prior->bound_hz, geometry);
    candidate.chirp.cfo_hz = at_prior ? prior->hz : candidate.own_cfo_hz;
    candidate.cfo_span_hz = at_prior ? prior->bound_hz : own;
    return true;
}

const sync::ChirpGeometry& RobustReceiver::geometryOf(sync::ChirpLength length) const {
    if (length == sync::ChirpLength::Short && short_geometry_) return *short_geometry_;
    assert(length == sync::ChirpLength::Full);
    return geometry_;
}

SampleTime RobustReceiver::reportLagOf(sync::ChirpLength length) const {
    if (length == sync::ChirpLength::Short && short_detector_) return short_detector_->reportLag();
    assert(length == sync::ChirpLength::Full);
    return detector_.reportLag();
}

}  // namespace ultra::rx

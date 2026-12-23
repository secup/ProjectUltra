// The prior a chirp named Short is read at (namedChirpPrior): the named-from frame's CFO, its span
// grown by the dial's drift up to the latest the named frame can start, and the full acquisition
// range where rx reported no span.

#include <cmath>
#include <limits>

#include "base/band.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/receiver_request.hpp"
#include "session/call_control.hpp"
#include "sync/cfo_tracker.hpp"
#include "sync/chirp.hpp"

using namespace ultra;

namespace {

constexpr SampleTime kFrameStart = 100'000;
constexpr SampleTime kFrom = 300'000;

// The age the drift is grown over: from the frame's chirp to the latest the named frame starts.
double ageSeconds(Band band) {
    const SampleTime latest = kFrom + session::CallControl::longFrameSamples(band) +
                              session::kMaxDeafAfter + session::kMaxAnswerLateness;
    return secondsFromSamples(latest - kFrameStart);
}

}  // namespace

ULTRA_TEST(aNamedChirpIsReadAtItsFramesCfoWithinItsSpanAndDrift) {
    const engine::HeardChirp frame{
        .band = Band::Wide, .start = kFrameStart, .cfo_hz = 7.3, .span_hz = 0.9};
    const sync::CfoPrior prior = engine::namedChirpPrior(frame, kFrom);
    CHECK(prior.hz == 7.3);
    CHECK(std::abs(prior.bound_hz - (0.9 + sync::kDialDriftHzPerS * ageSeconds(Band::Wide))) <
          1e-12);
    CHECK(!prior.certified);
}

// A join's span is unknown (NaN, rx.md): the prior spans the full acquisition range, so rx reads
// the Short chirp at its own reading and phantom bound.
ULTRA_TEST(anUnknownSpanGivesTheFullAcquisitionRange) {
    const engine::HeardChirp frame{.band = Band::Wide,
                                   .start = kFrameStart,
                                   .cfo_hz = -4.0,
                                   .span_hz = std::numeric_limits<double>::quiet_NaN()};
    const sync::CfoPrior prior = engine::namedChirpPrior(frame, kFrom);
    CHECK(prior.hz == -4.0);
    CHECK(std::abs(prior.bound_hz - (sync::kMaxChirpCfoHz +
                                     sync::kDialDriftHzPerS * ageSeconds(Band::Wide))) < 1e-12);
}

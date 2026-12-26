#include "rx/frame_lag.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include "base/units.hpp"
#include "dsp/analytic.hpp"
#include "rx/analytic_design.hpp"
#include "rx/frame_span.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"
#include "sync/clock_tracker.hpp"

namespace ultra::rx {

SampleTime receiverDecisionLag() {
    static const auto delay = static_cast<SampleTime>(
        dsp::AnalyticFilter(kReceiverAnalytic, kSampleRateHz).delaySamples());
    return delay + RobustReceiver::kStepSamples + 1;
}

phy::RobustFrameRead widestRead(Band band, const BurstExpectation& burst, bool finds_short) {
    constexpr double kSlope = sync::ClockTracker::kMaxPlausibleSlope;
    const sync::ChirpGeometry& full = sync::chirpOf(band, sync::ChirpLength::Full);
    double lock_spread = full.lock_spread_samples;
    double cfo_span = sync::phantomBoundHz(full);
    if (finds_short) {
        const sync::ChirpGeometry& brief = sync::chirpOf(band, sync::ChirpLength::Short);
        lock_spread = std::max(lock_spread, brief.lock_spread_samples);
        cfo_span = std::max(cfo_span, sync::phantomBoundHz(brief));
    }
    const SampleTime span =
        static_cast<SampleTime>(burst.members) * frameSamples(band, burst.member);
    return {.stride = heard(static_cast<SampleTime>(phy::kRobustSymbolSamples), 1.0 + kSlope),
            .timing_span_samples = kLockSigmas * lock_spread + kSlope * heard(span, 1.0 + kSlope),
            .cfo_span_hz = cfo_span,
            .drift_span_ppm = ppmFromFraction(kSlope)};
}

SampleTime frameDecisionLag(Band band, std::span<const BurstExpectation> bursts) {
    double tail = 0.0;
    for (const BurstExpectation& burst : bursts) {
        const auto reader =
            phy::robustModem(band, burst.member.modulation).make_reader(burst.member.code.air_bits);
        tail = std::max(tail, reader->tailSamples(widestRead(band, burst, true)));
    }
    return receiverDecisionLag() + static_cast<SampleTime>(std::ceil(tail));
}

SampleTime chirpShownAfter(Band band) {
    // The correlator is built for its lag alone: work for once.
    static const std::array<SampleTime, kBands.size()> lags = [] {
        std::array<SampleTime, kBands.size()> each{};
        std::ranges::transform(kBands, each.begin(), [](Band b) {
            return sync::ChirpDetector::pairKnownLag(sync::chirpOf(b, sync::ChirpLength::Full)) +
                   RobustReceiver::kStepSamples;
        });
        return each;
    }();
    return lags.at(indexOf(band));
}

}  // namespace ultra::rx

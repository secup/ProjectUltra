#include "sync/chirp_detector.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>

#include "base/units.hpp"

namespace ultra::sync {

namespace {

// The longest delay spread of one arrival: beyond ITU Poor's 2 ms.
constexpr double kMaxDelaySpreadS = 0.005;

// The per-sweep threshold on S * TB. The statistic's peaks are about fs / B samples wide, so it
// makes B independent trials a second; exponential noise passes T with probability e^-T.
double sweepThreshold(double false_alarms_per_hour, double noise_bandwidth_hz) {
    assert(false_alarms_per_hour > 0.0);
    return -std::log(false_alarms_per_hour / 3600.0 / noise_bandwidth_hz);
}

}  // namespace

ChirpDetector::ChirpDetector(const ChirpGeometry& geometry, double false_alarms_per_hour)
    : geometry_(geometry),
      correlator_(geometry),
      threshold_(sweepThreshold(false_alarms_per_hour, correlator_.noiseBandwidthHz())),
      // A CFO of df moves each sweep's peak by df fs / k: the pair's spacing moves twice that.
      cfo_window_(static_cast<SampleTime>(
          std::ceil(2.0 * kMaxChirpCfoHz * kSampleRateHz / geometry.sweepRateHzPerS()))),
      up_tracker_(threshold_, samplesFromSeconds(kMaxDelaySpreadS)),
      down_tracker_(threshold_, samplesFromSeconds(kMaxDelaySpreadS)) {}

void ChirpDetector::push(std::span<const float> audio, std::vector<ChirpDetection>& found) {
    const SampleTime spacing = sweepSpacingSamples(geometry_);
    const SampleTime stale = spacing + cfo_window_ + 4 * samplesFromSeconds(kMaxDelaySpreadS);
    for (const float sample : audio) {
        const ChirpStatistic statistic = correlator_.step(sample);
        if (auto up = up_tracker_.step(statistic.position, statistic.up)) {
            // An up sweep whose down sweep would have closed by now has none.
            std::erase_if(
                ups_, [&](const SweepPeak& old) { return old.position < up->position - stale; });
            ups_.push_back(*up);
        }
        if (auto down = down_tracker_.step(statistic.position, statistic.down)) pair(*down, found);
    }
}

// The strongest up sweep the CFO range puts in reach of this down sweep makes the pair. A CFO of
// df moves the up sweep's peak by -df fs / k and the down sweep's by +df fs / k.
void ChirpDetector::pair(const SweepPeak& down, std::vector<ChirpDetection>& found) {
    const auto spacing = static_cast<double>(sweepSpacingSamples(geometry_));
    const double down_at = static_cast<double>(down.position) + down.fraction;
    auto best = ups_.end();
    for (auto up = ups_.begin(); up != ups_.end(); ++up) {
        const double moved = down_at - static_cast<double>(up->position) - up->fraction - spacing;
        if (std::abs(moved) > static_cast<double>(cfo_window_)) continue;
        if (best == ups_.end() || up->strength > best->strength) best = up;
    }
    if (best == ups_.end()) return;
    const double up_at = static_cast<double>(best->position) + best->fraction;
    const double start = (up_at + down_at - spacing) / 2.0;
    const double whole = std::floor(start);
    const double hz_per_sample = geometry_.sweepRateHzPerS() / (2.0 * kSampleRateHz);
    found.push_back({.start = static_cast<SampleTime>(whole),
                     .start_fraction = start - whole,
                     .cfo_hz = (down_at - up_at - spacing) * hz_per_sample,
                     .strength = std::min(best->strength, down.strength)});
    ups_.erase(best);
}

}  // namespace ultra::sync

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

// Each sweep first closes the pair it ends (a down sweep an UpDown chirp, an up sweep a DownUp
// one); a sweep that closes none waits for the other sweep of its own chirp.
void ChirpDetector::push(std::span<const float> audio, std::vector<ChirpDetection>& found) {
    for (const float sample : audio) {
        const ChirpStatistic statistic = correlator_.step(sample);
        if (auto up = up_tracker_.step(statistic.position, statistic.up)) {
            if (!pair(*up, ChirpOrder::DownUp, found)) wait(ups_, *up);
        }
        if (auto down = down_tracker_.step(statistic.position, statistic.down)) {
            if (!pair(*down, ChirpOrder::UpDown, found)) wait(downs_, *down);
        }
    }
}

// A first sweep whose second would have closed by now has none.
void ChirpDetector::wait(std::vector<SweepPeak>& firsts, const SweepPeak& peak) const {
    const SampleTime stale =
        sweepSpacingSamples(geometry_) + cfo_window_ + 4 * samplesFromSeconds(kMaxDelaySpreadS);
    std::erase_if(firsts,
                  [&](const SweepPeak& old) { return old.position < peak.position - stale; });
    firsts.push_back(peak);
}

// The strongest first sweep the CFO range puts in reach of this second one makes the pair. A CFO
// of df moves the up sweep's peak by -df fs / k and the down sweep's by +df fs / k, whichever
// comes first: the pair's spacing moves by 2 df fs / k one way (UpDown) or the other (DownUp).
bool ChirpDetector::pair(const SweepPeak& second, ChirpOrder order,
                         std::vector<ChirpDetection>& found) {
    std::vector<SweepPeak>& firsts = order == ChirpOrder::UpDown ? ups_ : downs_;
    const auto spacing = static_cast<double>(sweepSpacingSamples(geometry_));
    const double second_at = static_cast<double>(second.position) + second.fraction;
    auto best = firsts.end();
    for (auto first = firsts.begin(); first != firsts.end(); ++first) {
        const double moved =
            second_at - static_cast<double>(first->position) - first->fraction - spacing;
        if (std::abs(moved) > static_cast<double>(cfo_window_)) continue;
        if (best == firsts.end() || first->strength > best->strength) best = first;
    }
    if (best == firsts.end()) return false;
    const double first_at = static_cast<double>(best->position) + best->fraction;
    const double start = (first_at + second_at - spacing) / 2.0;
    const double whole = std::floor(start);
    const double hz_per_sample = geometry_.sweepRateHzPerS() / (2.0 * kSampleRateHz);
    const double down_late = (second_at - first_at - spacing) * hz_per_sample;  // UpDown's sign
    found.push_back({.start = static_cast<SampleTime>(whole),
                     .start_fraction = start - whole,
                     .cfo_hz = order == ChirpOrder::UpDown ? down_late : -down_late,
                     .strength = std::min(best->strength, second.strength),
                     .order = order});
    firsts.erase(best);
    return true;
}

}  // namespace ultra::sync

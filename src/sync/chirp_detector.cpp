#include "sync/chirp_detector.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>

#include "base/units.hpp"
#include "sync/clock_tracker.hpp"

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

// A pair's spacing moves by 2 df fs / k for a CFO of df (each sweep's peak by df fs / k, the
// two the opposite ways), by up to one delay spread when the strongest path changes between
// the sweeps, and by the two sound cards' clock offset over one spacing.
SampleTime pairWindow(const ChirpGeometry& geometry, SampleTime max_spread) {
    const auto spacing = static_cast<double>(sweepSpacingSamples(geometry));
    return static_cast<SampleTime>(
               std::ceil(2.0 * kMaxChirpCfoHz * kSampleRateHz / geometry.sweepRateHzPerS())) +
           max_spread +
           static_cast<SampleTime>(std::ceil(ClockTracker::kMaxPlausibleSlope * spacing));
}

ChirpDetector::ChirpDetector(const ChirpGeometry& geometry, double false_alarms_per_hour)
    : geometry_(geometry),
      correlator_(geometry),
      threshold_(sweepThreshold(false_alarms_per_hour, correlator_.noiseBandwidthHz())),
      max_spread_(samplesFromSeconds(kMaxDelaySpreadS)),
      window_(pairWindow(geometry, max_spread_)),
      up_tracker_(threshold_, max_spread_),
      down_tracker_(threshold_, max_spread_) {}

SampleTime ChirpDetector::reportLag() const {
    return correlator_.lag() + 2 * (sweepSpacingSamples(geometry_) + window_ + max_spread_) + 1;
}

// Every sweep may end a pair and begin another, and a stray sweep one spacing before a chirp
// could take its first sweep (Codex on #130). So a pair is decided only once every pair that
// competes for one of its sweeps is known, and the stronger pair takes the sweeps: each sweep is
// in at most one chirp, and the likelier pairing of them wins.
void ChirpDetector::push(std::span<const float> audio, std::vector<ChirpDetection>& found) {
    for (const float sample : audio) {
        const ChirpStatistic statistic = correlator_.step(sample);
        if (auto up = up_tracker_.step(statistic.position, statistic.up))
            sweep(*up, ChirpOrder::UpDown);
        if (auto down = down_tracker_.step(statistic.position, statistic.down))
            sweep(*down, ChirpOrder::DownUp);
        if (!pending_.empty()) decide(statistic.position, found);
    }
}

void ChirpDetector::finish(std::vector<ChirpDetection>& found) {
    decide(std::numeric_limits<SampleTime>::max(), found);
}

// The pairs this sweep ends, with every recent sweep of the other kind its spacing allows; then
// it waits to begin its own. A sweep whose partner would have closed by now begins none.
void ChirpDetector::sweep(const SweepPeak& peak, ChirpOrder begins) {
    const auto spacing = static_cast<double>(sweepSpacingSamples(geometry_));
    const double at = static_cast<double>(peak.position) + peak.fraction;
    const std::uint64_t id = next_id_++;
    const SampleTime due = peak.position + sweepSpacingSamples(geometry_) + window_ +
                           2 * max_spread_ + 1;  // the tracker closes a sweep 2 spreads after it
    for (const Sweep& first : sweeps_) {
        if (first.begins == begins) continue;
        const double moved =
            at - static_cast<double>(first.peak.position) - first.peak.fraction - spacing;
        if (std::abs(moved) > static_cast<double>(window_)) continue;
        pending_.push_back({.detection = detection(first.peak, peak, first.begins),
                            .first = first.id,
                            .second = id,
                            .due = due});
    }
    const SampleTime reach = sweepSpacingSamples(geometry_) + window_ + 2 * max_spread_;
    std::erase_if(sweeps_,
                  [&](const Sweep& old) { return old.peak.position + reach < peak.position; });
    sweeps_.push_back({.peak = peak, .begins = begins, .id = id});
}

// Whether `pairing` is taken when the pairs known now are taken strongest first, each unless it
// shares a sweep with one taken before it; equal strengths: the earlier pair.
bool ChirpDetector::takenAmongKnown(const Pairing& pairing) const {
    std::vector<const Pairing*> order;
    order.reserve(pending_.size());
    for (const Pairing& known : pending_)
        order.push_back(&known);
    std::ranges::stable_sort(order, [](const Pairing* a, const Pairing* b) {
        return a->detection.strength > b->detection.strength;
    });
    std::vector<const Pairing*> taken;
    for (const Pairing* candidate : order) {
        if (std::ranges::any_of(taken,
                                [candidate](const Pairing* t) { return shares(*t, *candidate); }))
            continue;
        if (candidate == &pairing) return true;
        taken.push_back(candidate);
    }
    return false;
}

// Each pair due by `now` is settled for good on the pairs known then (takenAmongKnown): taken, it
// becomes a chirp and the pairs sharing a sweep with it are dropped; not taken, it alone is
// dropped. Every pair that shares a sweep with it is known by its due, but such a pair's own
// rivals may not be (Codex on #130): waiting on them chained each decision to the next sweep's,
// past reportLag(). A pair dropped for one that loses later is a chirp missed, which a retry
// recovers; one reported late let rx judge a frame under the wrong acceptance.
void ChirpDetector::decide(SampleTime now, std::vector<ChirpDetection>& found) {
    for (std::size_t n = 0; n < pending_.size();) {
        if (pending_[n].due > now) {
            ++n;
            continue;
        }
        const Pairing settled = pending_[n];
        if (!takenAmongKnown(pending_[n])) {
            pending_.erase(pending_.begin() + static_cast<std::ptrdiff_t>(n));
            continue;
        }
        found.push_back(settled.detection);
        std::erase_if(pending_, [&](const Pairing& p) { return shares(p, settled); });
        std::erase_if(sweeps_, [&](const Sweep& s) {
            return s.id == settled.first || s.id == settled.second;
        });
        n = 0;
    }
}

// The chirp two sweeps make. A CFO of df moves the up sweep's peak by -df fs / k and the down
// sweep's by +df fs / k, whichever comes first: the pair's spacing moves by 2 df fs / k one way
// (UpDown) or the other (DownUp).
ChirpDetection ChirpDetector::detection(const SweepPeak& first, const SweepPeak& second,
                                        ChirpOrder order) const {
    const auto spacing = static_cast<double>(sweepSpacingSamples(geometry_));
    const double first_at = static_cast<double>(first.position) + first.fraction;
    const double second_at = static_cast<double>(second.position) + second.fraction;
    const double start = (first_at + second_at - spacing) / 2.0;
    const double whole = std::floor(start);
    const double hz_per_sample = geometry_.sweepRateHzPerS() / (2.0 * kSampleRateHz);
    const double down_late = (second_at - first_at - spacing) * hz_per_sample;  // UpDown's sign
    return {.start = static_cast<SampleTime>(whole),
            .start_fraction = start - whole,
            .cfo_hz = order == ChirpOrder::UpDown ? down_late : -down_late,
            .strength = std::min(first.strength, second.strength),
            .order = order};
}

}  // namespace ultra::sync

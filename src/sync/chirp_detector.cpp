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

// Nominal threshold on S * TB. Neighbouring lags are correlated. Sweep
// clusters and false pairs need separate measurements (docs/design/sync.md).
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

namespace {

// How long after the correlator's statistic a pair is reported: its second sweep one spacing on,
// that sweep's own partner window after it and the trackers' closing (one delay spread each).
SampleTime pairingDelay(const ChirpGeometry& geometry) {
    const SampleTime max_spread = samplesFromSeconds(kMaxDelaySpreadS);
    return 2 * (sweepSpacingSamples(geometry) + pairWindow(geometry, max_spread) + max_spread) + 1;
}

}  // namespace

ChirpDetector::ChirpDetector(const ChirpGeometry& geometry, double false_alarms_per_hour)
    : ChirpDetector(geometry, false_alarms_per_hour, {}) {}

ChirpDetector::ChirpDetector(const ChirpGeometry& geometry, double false_alarms_per_hour,
                             std::span<ChirpEvidence> slots,
                             std::optional<SampleTime> max_report_lag)
    : geometry_(geometry),
      correlator_(geometry, max_report_lag ? std::optional<SampleTime>(*max_report_lag -
                                                                       pairingDelay(geometry))
                                           : std::nullopt),
      threshold_(sweepThreshold(false_alarms_per_hour, correlator_.noiseBandwidthHz())),
      max_spread_(samplesFromSeconds(kMaxDelaySpreadS)),
      window_(pairWindow(geometry, max_spread_)),
      up_tracker_(threshold_, max_spread_),
      down_tracker_(threshold_, max_spread_),
      leakage_(geometry, correlator_, max_spread_),
      slots_(slots) {
    assert(!max_report_lag || reportLag() <= *max_report_lag);
    if (!slots.empty()) {
        capacity_ =
            static_cast<std::size_t>(reportLag() - correlator_.lag() + 2 * kChirpMargin + 1);
        history_ = std::make_unique<ChirpCorrelations[]>(capacity_);
    }
}

std::optional<SampleTime> ChirpDetector::reportLagWithin(const ChirpGeometry& geometry,
                                                         SampleTime max_report_lag) {
    const SampleTime pairing = pairingDelay(geometry);
    const SampleTime lag = ChirpCorrelator(geometry, max_report_lag - pairing).lag() + pairing;
    return lag <= max_report_lag ? std::optional(lag) : std::nullopt;
}

SampleTime ChirpDetector::reportLag() const {
    return correlator_.lag() + pairingDelay(geometry_);
}

// Every sweep may end a pair and begin another, and a stray sweep one spacing before a chirp
// could take its first sweep (Codex on #130). So a pair is decided only once every pair that
// competes for one of its sweeps is known, and the stronger pair takes the sweeps: each sweep is
// in at most one chirp, and the likelier pairing of them wins.
void ChirpDetector::push(std::span<const float> audio, std::vector<ChirpDetection>& found) {
    for (const float sample : audio) {
        const ChirpStatistic statistic = slots_.empty() ? correlator_.step(sample) : record(sample);
        leakage_.add(statistic.position + correlator_.bandLead(), statistic.band_energy);
        if (auto up = up_tracker_.step(statistic.position, statistic.up))
            sweep(*up, ChirpOrder::UpDown);
        if (auto down = down_tracker_.step(statistic.position, statistic.down))
            sweep(*down, ChirpOrder::DownUp);
        if (!pending_.empty()) decide(statistic.position, found);
    }
}

ChirpStatistic ChirpDetector::record(float sample) {
    const ChirpStatistic statistic = correlator_.step(sample, &history_[head_]);
    if (++head_ == capacity_) head_ = 0;
    ++recorded_;
    return statistic;
}

bool ChirpDetector::copyLags(SampleTime peak, dsp::Complex ChirpCorrelations::* direction,
                             ChirpLags& lags) const {
    // Recording starts at statistic position -lag(). finish() advances pair
    // decisions without producing samples, so check the actual written extent.
    const SampleTime first = peak - kChirpMargin + correlator_.lag();
    const SampleTime age = recorded_ - first;
    if (first < 0 || age < static_cast<SampleTime>(lags.size()) ||
        age > static_cast<SampleTime>(capacity_))
        return false;
    std::size_t at = (head_ + capacity_ - static_cast<std::size_t>(age)) % capacity_;
    for (auto& value : lags) {
        value = history_[at].*direction;
        if (++at == capacity_) at = 0;
    }
    return true;
}

void ChirpDetector::capture(const Pairing& pair) {
    if (slots_.empty()) return;
    if (filled_ == slots_.size()) {
        ++dropped_;
        return;
    }
    auto& output = slots_[filled_];
    if (!copyLags(pair.up_position, &ChirpCorrelations::up, output.up) ||
        !copyLags(pair.down_position, &ChirpCorrelations::down, output.down)) {
        ++dropped_;
        return;
    }
    output.detection = pair.detection;
    output.up_position = pair.up_position;
    output.down_position = pair.down_position;
    ++filled_;
}

void ChirpDetector::finish(std::vector<ChirpDetection>& found) {
    decide(std::numeric_limits<SampleTime>::max(), found);
}

// The pairs this sweep ends, with every recent sweep of the other kind its spacing allows; then
// it waits to begin its own. A sweep whose partner would have closed by now begins none. A
// cross-response of a stronger opposite sweep is no sweep (crossResponse).
void ChirpDetector::sweep(const SweepPeak& peak, ChirpOrder begins) {
    if (crossResponse({.peak = peak, .begins = begins})) return;
    const auto spacing = static_cast<double>(sweepSpacingSamples(geometry_));
    const double at = static_cast<double>(peak.position) + peak.fraction;
    const SampleTime due = peak.position + sweepSpacingSamples(geometry_) + window_ +
                           2 * max_spread_ + 1;  // the tracker closes a sweep 2 spreads after it
    for (const Sweep& first : sweeps_) {
        if (first.begins == begins) continue;
        const double moved =
            at - static_cast<double>(first.peak.position) - first.peak.fraction - spacing;
        if (std::abs(moved) > static_cast<double>(window_)) continue;
        pending_.push_back({.detection = detection(first.peak, peak, first.begins),
                            .due = due,
                            .up_position = first.begins == ChirpOrder::UpDown ? first.peak.position
                                                                              : peak.position,
                            .down_position = first.begins == ChirpOrder::DownUp
                                                 ? first.peak.position
                                                 : peak.position});
    }
    const SampleTime reach = sweepSpacingSamples(geometry_) + window_ + 2 * max_spread_;
    std::erase_if(sweeps_,
                  [&](const Sweep& old) { return old.peak.position + reach < peak.position; });
    sweeps_.push_back({.peak = peak, .begins = begins});
}

// Whether `heard` is a cross-response of a stronger opposite sweep heard before it; if not, every
// weaker opposite sweep it explains is forgotten. Both happen before any pair of theirs is due:
// the later of two sweeps within reach closes before a pair ending in the earlier is decided
// (reach N + shift + 3 spreads < spacing + window + 2 spreads, the gap being longer than a spread).
bool ChirpDetector::crossResponse(const Sweep& heard) {
    const SampleTime oldest = heard.peak.position - leakage_.reach() - 3 * max_spread_;
    std::erase_if(heard_, [&](const Sweep& old) { return old.peak.position < oldest; });
    const auto apart = [&](const Sweep& other) {
        return other.begins != heard.begins &&
               std::abs(other.peak.position - heard.peak.position) < leakage_.reach();
    };
    for (const Sweep& other : heard_) {
        if (apart(other) && other.peak.strength > heard.peak.strength &&
            leakage_.explains(other.peak.position, heard.peak.position, heard.peak.strength))
            return true;
    }
    std::erase_if(heard_, [&](const Sweep& other) {
        const bool explained =
            apart(other) && other.peak.strength < heard.peak.strength &&
            leakage_.explains(heard.peak.position, other.peak.position, other.peak.strength);
        if (explained) forget(other);
        return explained;
    });
    heard_.push_back(heard);
    return false;
}

// A sweep found a cross-response: it begins no pair, and ends none.
void ChirpDetector::forget(const Sweep& gone) {
    const bool up = gone.begins == ChirpOrder::UpDown;
    std::erase_if(sweeps_, [&](const Sweep& s) {
        return s.begins == gone.begins && s.peak.position == gone.peak.position;
    });
    std::erase_if(pending_, [&](const Pairing& p) {
        return (up ? p.up_position : p.down_position) == gone.peak.position;
    });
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
        capture(settled);
        std::erase_if(pending_, [&](const Pairing& p) { return shares(p, settled); });
        std::erase_if(sweeps_, [&](const Sweep& s) {
            return s.peak.position ==
                   (s.begins == ChirpOrder::UpDown ? settled.up_position : settled.down_position);
        });
        n = 0;
    }
}

double chirpStartAtRatio(const ChirpDetection& detection, const ChirpGeometry& geometry,
                         double ratio) {
    // A matched sweep follows its centre: stretching T by epsilon shifts both peaks
    // by epsilon T/2 to first order. The second also moves by epsilon D, D the
    // spacing. The midpoint below removes only nominal D/2 (docs/design/rx.md).
    const auto span = sweepSamples(geometry) + sweepSpacingSamples(geometry);
    const double raw = static_cast<double>(detection.start) + detection.start_fraction;
    return raw - (ratio - 1.0) * static_cast<double>(span) / 2.0;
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

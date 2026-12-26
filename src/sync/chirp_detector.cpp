#include "sync/chirp_detector.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>

#include "base/units.hpp"
#include "sync/clock_tracker.hpp"

namespace ultra::sync {

namespace {

// Nominal threshold on S * TB. Neighbouring lags are correlated. Sweep
// clusters and false pairs need separate measurements (docs/design/sync.md).
double sweepThreshold(double false_alarms_per_hour, double noise_bandwidth_hz) {
    assert(false_alarms_per_hour > 0.0);
    return -std::log(false_alarms_per_hour / 3600.0 / noise_bandwidth_hz);
}

// A pair's spacing moves by 2 df fs / k for a CFO of df (each sweep's peak by df fs / k, the
// two the opposite ways), by up to one delay spread when the strongest path changes between
// the sweeps, and by the two sound cards' clock offset over one spacing.
SampleTime pairWindow(const ChirpGeometry& geometry) {
    const auto spacing = static_cast<double>(sweepSpacingSamples(geometry));
    return static_cast<SampleTime>(
               std::ceil(2.0 * kMaxChirpCfoHz * kSampleRateHz / geometry.sweepRateHzPerS())) +
           kChirpMargin +
           static_cast<SampleTime>(std::ceil(ClockTracker::kMaxPlausibleSlope * spacing));
}

// How long after the correlator's statistic a pair is reported: its second sweep one spacing on,
// that sweep's own partner window after it and the trackers' closing (one delay spread each).
SampleTime pairingDelay(const ChirpGeometry& geometry) {
    return 2 * (sweepSpacingSamples(geometry) + pairWindow(geometry) + kChirpMargin) + 1;
}

// The same up to where the pair itself is known: its second sweep, at the furthest its spacing
// moves it from the midpoint, and that sweep's tracker closing.
SampleTime pairKnownDelay(const ChirpGeometry& geometry) {
    return sweepSpacingSamples(geometry) + (pairWindow(geometry) + 1) / 2 + 2 * kChirpMargin + 2;
}

std::optional<SampleTime> correlatorBound(const ChirpGeometry& geometry,
                                          std::optional<SampleTime> max_report_lag) {
    if (!max_report_lag) return std::nullopt;
    return *max_report_lag - pairingDelay(geometry);
}

// The report lags of a detector whose correlator lags `lag`: every rival known, and held to the
// bound, if one is given. Under the bound a pair may be taken before a stronger one that shares
// its second sweep is known (docs/design/sync.md, how seldom).
ReportSchedule scheduleOf(const ChirpGeometry& geometry, SampleTime lag,
                          std::optional<SampleTime> max_report_lag) {
    const SampleTime every_rival = lag + pairingDelay(geometry);
    return {max_report_lag ? std::min(every_rival, *max_report_lag) : every_rival, every_rival};
}

// How far a detection's start moves per unit of clock slope.
double clockLever(const ChirpGeometry& geometry) {
    // A matched sweep follows its centre: stretching T by epsilon shifts both peaks
    // by epsilon T/2 to first order. The second also moves by epsilon D, D the
    // spacing. The detection's midpoint removes only nominal D/2 (docs/design/rx.md).
    return static_cast<double>(sweepSamples(geometry) + sweepSpacingSamples(geometry)) / 2.0;
}

}  // namespace

ChirpDetector::ChirpDetector(const ChirpGeometry& geometry, double false_alarms_per_hour,
                             std::optional<SampleTime> max_report_lag)
    : geometry_(geometry),
      correlator_(geometry, correlatorBound(geometry, max_report_lag)),
      schedule_(scheduleOf(geometry, correlator_.lag(), max_report_lag)),
      threshold_(sweepThreshold(false_alarms_per_hour, correlator_.noiseBandwidthHz())),
      window_(pairWindow(geometry)),
      up_tracker_(threshold_, kChirpMargin),
      down_tracker_(threshold_, kChirpMargin),
      leakage_(geometry, correlator_, kChirpMargin) {
    assert(reportLag() - correlator_.lag() >= pairKnownDelay(geometry));
}

std::optional<SampleTime> ChirpDetector::reportLagWithin(const ChirpGeometry& geometry,
                                                         SampleTime max_report_lag) {
    if (max_report_lag <= 0) return std::nullopt;
    const SampleTime lag =
        ChirpCorrelator(geometry, correlatorBound(geometry, max_report_lag)).lag();
    const SampleTime report = scheduleOf(geometry, lag, max_report_lag).bounded();
    return report - lag >= pairKnownDelay(geometry) ? std::optional(report) : std::nullopt;
}

SampleTime ChirpDetector::pairKnownLag(const ChirpGeometry& geometry) {
    return ChirpCorrelator(geometry, std::nullopt).lag() + pairKnownDelay(geometry);
}

// Every sweep may end a pair and begin another, and a stray sweep one spacing before a chirp could
// take its first sweep. So a pair is decided only once every pair that competes for one of its
// sweeps is known (or the report bound comes), and the stronger pair takes the sweeps: each sweep
// is in at most one chirp, and the likelier pairing of them wins.
void ChirpDetector::push(std::span<const float> audio, std::vector<ChirpDetection>& found) {
    for (const float sample : audio) {
        const ChirpStatistic statistic = correlator_.step(sample);
        leakage_.add(statistic.position + correlator_.bandLead(), statistic.band_energy);
        if (auto up = up_tracker_.step(statistic.position, statistic.up))
            sweep(*up, ChirpOrder::UpDown);
        if (auto down = down_tracker_.step(statistic.position, statistic.down))
            sweep(*down, ChirpOrder::DownUp);
        if (!pending_.empty()) decide(statistic.position, found);
    }
    taken_ += static_cast<SampleTime>(audio.size());
}

void ChirpDetector::finish(std::vector<ChirpDetection>& found) {
    decide(std::numeric_limits<SampleTime>::max(), found);
}

// The pairs this sweep ends, with every recent sweep of the other kind its spacing allows; then
// it waits to begin its own. A sweep whose partner would have closed by now begins none. A
// cross-response of a stronger opposite sweep is no sweep (crossResponse).
void ChirpDetector::sweep(const SweepPeak& peak, ChirpOrder begins) {
    if (last_ && peak.arrival == (begins == ChirpOrder::UpDown ? last_->up : last_->down).arrival)
        return;
    if (crossResponse({.peak = peak, .begins = begins})) return;
    const auto spacing = static_cast<double>(sweepSpacingSamples(geometry_));
    const double at = static_cast<double>(peak.position) + peak.fraction;
    const SampleTime rivals_known = peak.position + sweepSpacingSamples(geometry_) + window_ +
                                    2 * kChirpMargin +
                                    1;  // the tracker closes a sweep 2 spreads after it
    // A later piece of an arrival can begin a pair with a partner as much later.
    for (Pairing& known : pending_)
        if (known.second.begins == begins && known.second.peak.arrival == peak.arrival)
            known.rivals_known = std::max(known.rivals_known, rivals_known);
    for (const Sweep& first : sweeps_) {
        if (first.begins == begins) continue;
        const double moved =
            at - static_cast<double>(first.peak.position) - first.peak.fraction - spacing;
        if (std::abs(moved) > static_cast<double>(window_)) continue;
        const ChirpDetection pair = detection(first.peak, peak, first.begins);
        pending_.push_back({.detection = pair,
                            .rivals_known = rivals_known,
                            .up = first.begins == ChirpOrder::UpDown ? first.peak : peak,
                            .down = first.begins == ChirpOrder::DownUp ? first.peak : peak,
                            .second = {.peak = peak, .begins = begins}});
    }
    const SampleTime reach = sweepSpacingSamples(geometry_) + window_ + 2 * kChirpMargin;
    std::erase_if(sweeps_,
                  [&](const Sweep& old) { return old.peak.position + reach < peak.position; });
    sweeps_.push_back({.peak = peak, .begins = begins});
}

// Whether `heard` is a cross-response of a stronger opposite sweep heard before it; if not, every
// weaker opposite sweep it explains is forgotten. Both happen before any pair of theirs is due,
// a report bound apart (mayAnswerALaterSweep):
// the later of two sweeps within reach closes before a pair ending in the earlier is decided
// (reach N + shift + 3 spreads < spacing + window + 2 spreads, the gap being longer than a spread).
bool ChirpDetector::crossResponse(const Sweep& heard) {
    const SampleTime oldest = heard.peak.position - leakage_.reach() - 3 * kChirpMargin;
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

// Whether `heard`, the second sweep of a pair a report bound decides at `now`, may be the
// cross-response of a sweep not known yet: one the tracker has not closed, three spreads after it.
bool ChirpDetector::mayAnswerALaterSweep(const Sweep& heard, SampleTime now) const {
    const SampleTime earliest = now - 3 * kChirpMargin;
    return earliest < heard.peak.position + leakage_.reach() &&
           leakage_.mayBeOfLater(earliest, heard.peak.position, heard.peak.strength);
}

// A sweep found a cross-response: it begins no pair, and ends none.
void ChirpDetector::forget(const Sweep& gone) {
    const bool up = gone.begins == ChirpOrder::UpDown;
    std::erase_if(sweeps_, [&](const Sweep& s) {
        return s.begins == gone.begins && s.peak.position == gone.peak.position;
    });
    std::erase_if(pending_, [&](const Pairing& p) {
        return (up ? p.up : p.down).position == gone.peak.position;
    });
}

bool ChirpDetector::chirpWaiting(SampleTime from) const {
    return std::ranges::any_of(
        pending_, [from](const Pairing& known) { return known.detection.start >= from; });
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

// Every rival known, or the report bound where its chirp starts, on the correlator's statistic.
SampleTime ChirpDetector::dueOf(const Pairing& pairing) const {
    const SampleTime start = pairing.detection.start;
    return std::min(pairing.rivals_known, start + schedule_.lagAt(start) - correlator_.lag());
}

// Each pair due by `now` is settled for good on the pairs known then (takenAmongKnown): taken, it
// becomes a chirp and the pairs sharing a sweep with it are dropped; not taken, it alone is
// dropped. Without a report bound every pair that shares a sweep with it is known by its due, but
// such a pair's own rivals may not be: waiting on them chained each decision to the next sweep's,
// past reportLag(). A pair dropped for one that loses later is a chirp missed, which a retry
// recovers; one reported late let rx judge a frame under the wrong acceptance.
void ChirpDetector::decide(SampleTime now, std::vector<ChirpDetection>& found) {
    for (std::size_t n = 0; n < pending_.size();) {
        if (dueOf(pending_[n]) > now) {
            ++n;
            continue;
        }
        const Pairing settled = pending_[n];
        if (mayAnswerALaterSweep(settled.second, dueOf(settled))) {
            forget(settled.second);
            n = 0;
            continue;
        }
        if (!takenAmongKnown(pending_[n])) {
            pending_.erase(pending_.begin() + static_cast<std::ptrdiff_t>(n));
            continue;
        }
        found.push_back(settled.detection);
        std::erase_if(pending_, [&](const Pairing& p) { return shares(p, settled); });
        std::erase_if(sweeps_, [&](const Sweep& s) {
            return s.peak.arrival ==
                   (s.begins == ChirpOrder::UpDown ? settled.up : settled.down).arrival;
        });
        last_ = settled;
        n = 0;
    }
}

double chirpStartAtRatio(const ChirpDetection& detection, const ChirpGeometry& geometry,
                         double ratio) {
    const double raw = static_cast<double>(detection.start) + detection.start_fraction;
    return raw - (ratio - 1.0) * clockLever(geometry);
}

SampleTime furthestClockMove(const ChirpGeometry& geometry) {
    return static_cast<SampleTime>(
        std::ceil(ClockTracker::kMaxPlausibleSlope * clockLever(geometry)));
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

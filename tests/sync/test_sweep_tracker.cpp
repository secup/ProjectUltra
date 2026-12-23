#include <cmath>
#include <complex>
#include <cstddef>
#include <optional>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "sync/chirp.hpp"
#include "sync/sweep_tracker.hpp"

namespace ultra::sync {

namespace {

constexpr double kThreshold = 16.0;
constexpr SampleTime kSpread = 240;

struct Peak {
    SampleTime at;
    double strength;
};

// Narrow peaks (each half as strong either side), then quiet until every cluster has closed.
std::vector<SweepPeak> trackAll(const std::vector<Peak>& peaks) {
    std::vector<double> statistic(1200, 0.0);
    for (const Peak& peak : peaks) {
        const auto at = static_cast<std::size_t>(peak.at);
        statistic[at] = peak.strength;
        statistic[at - 1] = peak.strength / 2.0;
        statistic[at + 1] = peak.strength / 2.0;
    }
    SweepTracker tracker(kThreshold, kSpread);
    std::vector<SweepPeak> closed;
    for (std::size_t i = 0; i < statistic.size(); ++i)
        if (auto peak = tracker.step(static_cast<SampleTime>(i), statistic[i]))
            closed.push_back(*peak);
    return closed;
}

// One cluster of narrow peaks: the last cluster closed.
std::optional<SweepPeak> track(const std::vector<Peak>& peaks) {
    const std::vector<SweepPeak> closed = trackAll(peaks);
    if (closed.empty()) return std::nullopt;
    return closed.back();
}

SampleTime timedAt(double earlier, double strongest) {
    const std::optional<SweepPeak> peak = track({{100, earlier}, {129, strongest}});
    CHECK(peak.has_value());
    return peak ? peak->position : -1;
}

// The largest |R(d)|^2 / |R(0)|^2 of the sweep's autocorrelation past its main lobe (its first
// minimum), out to the longest delay spread a cluster holds.
double highestSidelobe(const ChirpGeometry& geometry) {
    const std::vector<dsp::Complex> sweep = chirpSweep(geometry, true);
    const auto lag_power = [&sweep](std::size_t lag) {
        std::complex<double> sum{};
        for (std::size_t i = lag; i < sweep.size(); ++i)
            sum += std::complex<double>(sweep[i]) * std::conj(std::complex<double>(sweep[i - lag]));
        return std::norm(sum);
    };
    const double peak = lag_power(0);
    double previous = peak;
    bool past_main_lobe = false;
    double highest = 0.0;
    for (std::size_t lag = 1; lag <= static_cast<std::size_t>(kSpread); ++lag) {
        const double power = lag_power(lag);
        past_main_lobe = past_main_lobe || power > previous;
        if (past_main_lobe) highest = std::max(highest, power / peak);
        previous = power;
    }
    return highest;
}

}  // namespace

// The constant the earlier-path level rests on is the sweeps' own: about -13.3 dB (sin(x) / x),
// not above it.
ULTRA_TEST(theSidelobeLevelBoundsBothSweeps) {
    for (const ChirpGeometry& geometry : {kWideChirp, kNarrowChirp}) {
        const double sidelobe = highestSidelobe(geometry);
        CHECK(sidelobe <= kSidelobeLevel);
        CHECK(sidelobe >= 0.8 * kSidelobeLevel);
    }
}

// The tenth binds at a high SNR; at a low one the strongest's sidelobe plus the noise does:
// (sqrt(0.05 * 170) + sqrt(ln 1e4))^2 = 35.4 for a strongest of 170 (-8 dB).
ULTRA_TEST(thePathLevelIsATenthOrTheSidelobeAndTheNoise) {
    CHECK_NEAR(pathLevel(1200.0), 120.0, 1e-9);
    CHECK_NEAR(pathLevel(170.0), 35.4, 0.1);
    CHECK(pathLevel(kThreshold) <= kThreshold);
}

// A sweep at -8 dB (strongest 170) whose first sidelobe noise lifted to 0.12 of it, above the
// threshold: timed on the strongest, not 29 samples early. A real path at 0.3 still counts, and at
// a high SNR so does one at 0.12, but not one below the tenth.
ULTRA_TEST(anEarlierPathMustBeatTheSidelobeAndTheNoise) {
    CHECK(timedAt(0.12 * 170.0, 170.0) == 129);
    CHECK(timedAt(0.3 * 170.0, 170.0) == 100);
    CHECK(timedAt(0.12 * 1200.0, 1200.0) == 100);
    CHECK(timedAt(0.09 * 1200.0, 1200.0) == 129);
}

// An arrival's span counts from its earliest path, not from the first sample above the threshold:
// weak lags ahead of it (the skirt of a 500 Hz path that ITU Poor's Doppler smeared over about
// 100 samples, a sidelobe) do not split it. Counted from the first sample, the skirt here (17 at
// 1, 200 and 550) took the span, and the strongest path, 320 samples after the earliest, closed
// as a second sweep of its own.
ULTRA_TEST(aSkirtAheadOfTheEarliestPathDoesNotSplitTheArrival) {
    const std::vector<SweepPeak> closed =
        trackAll({{1, 17.0}, {200, 17.0}, {380, 150.0}, {550, 17.0}, {700, 300.0}});
    CHECK(closed.size() == 1);
    if (closed.size() != 1) return;
    CHECK(closed[0].position == 380);
    CHECK_NEAR(closed[0].strength, 300.0, 1e-9);
}

// The bound: a cluster ends three spreads after its first sample, even while each path, 200
// samples after the last and a hundred times as strong, makes itself the earliest at its level.
// Without it this one never closed while the statistic kept rising.
ULTRA_TEST(aClusterEndsThreeSpreadsAfterItsFirstSample) {
    const std::vector<SweepPeak> closed =
        trackAll({{1, 17.0}, {201, 1.7e3}, {401, 1.7e5}, {601, 1.7e7}, {801, 1.7e9}});
    CHECK(closed.size() == 2);
    if (closed.size() != 2) return;
    CHECK(closed[0].position == 601);
    CHECK(closed[1].position == 801);
    CHECK(closed[0].arrival == closed[1].arrival);
}

// A strong path's skirt still above the threshold where its cluster's span ends: it falls to the
// end, so it is no sweep. A maximum on it is a piece of the same arrival, and a peak after a spread
// of quiet is another arrival.
ULTRA_TEST(aSkirtPastTheSpanIsNoArrivalOfItsOwn) {
    for (const bool bump : {false, true}) {
        SweepTracker tracker(kThreshold, kSpread);
        std::vector<SweepPeak> closed;
        for (SampleTime i = 0; i < 2400; ++i) {
            const auto past = static_cast<double>(i - 100);
            double strength = i < 100 ? 0.0 : 400.0 * std::exp(-past / 200.0);
            if (bump && i == 600) strength = 40.0;
            if (i == 1500) strength = 100.0;
            if (auto peak = tracker.step(i, strength)) closed.push_back(*peak);
        }
        CHECK(closed.size() == (bump ? 3 : 2));
        if (closed.size() < 2) continue;
        CHECK(closed.front().position == 100 && closed.back().position == 1500);
        CHECK(closed.front().arrival != closed.back().arrival);
        if (bump) CHECK(closed[1].position == 600 && closed[1].arrival == closed[0].arrival);
    }
}

}  // namespace ultra::sync

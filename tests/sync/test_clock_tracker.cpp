#include <array>
#include <cmath>
#include <cstdint>

#include "check.hpp"
#include "sim/random.hpp"
#include "sync/clock_tracker.hpp"

namespace ultra::sync {

namespace {

// Three 16-FSK data members (162 symbols of 1024 samples each) after their chirp.
constexpr std::array<double, 3> kNominal{0.0, 165'888.0, 331'776.0};

// One burst's members at a clock offset of `ppm`, each misread by Gaussian noise of `sigma`
// samples (AWGN: well under a sample; fading: the paths' mean delay wanders by several).
std::array<ClockPoint, 3> burst(double ppm, double sigma, sim::Random& random) {
    std::array<ClockPoint, 3> points{};
    const double start = 20.0 * random.gaussian();  // the chirp's own timing error: no slope
    for (std::size_t k = 0; k < points.size(); ++k)
        points[k] = {.nominal = kNominal[k],
                     .offset = start + ppm * 1e-6 * kNominal[k] + sigma * random.gaussian()};
    return points;
}

}  // namespace

// On AWGN a member is timed to about half a sample, a burst's slope to about 3 ppm. One burst is
// never trusted, and two rarely (Student's t at one degree of freedom is 236); the third burst at
// 100 ppm gives the ratio within 2 ppm.
ULTRA_TEST(aSteadyClockOffsetIsFoundFromThreeBursts) {
    sim::Random random(1);
    ClockTracker tracker;
    tracker.addBurst(burst(100.0, 0.5, random));
    CHECK(tracker.bursts() == 1 && !tracker.significant() && tracker.ratio() == 1.0);
    tracker.addBurst(burst(100.0, 0.5, random));
    tracker.addBurst(burst(100.0, 0.5, random));
    CHECK(tracker.significant());
    CHECK(std::abs(tracker.ratio() - (1.0 + 100e-6)) < 2e-6);
}

// No drift, members misread by 8 samples (fading): over 2000 sessions of 8 bursts, a decision is
// significant at about the test's 0.27 %, and then by about a burst's slope noise (OLS: 8 samples
// over 166k by root 2, 34 ppm): under 200 ppm.
ULTRA_TEST(noDriftOnFadingIsRarelyCorrected) {
    sim::Random random(2);
    int decisions = 0;
    int corrected = 0;
    for (int session = 0; session < 2000; ++session) {
        ClockTracker tracker;
        for (std::size_t b = 0; b < ClockTracker::kWindowBursts; ++b) {
            tracker.addBurst(burst(0.0, 8.0, random));
            if (tracker.bursts() < 2) continue;
            ++decisions;
            if (!tracker.significant()) continue;
            ++corrected;
            CHECK(std::abs(tracker.slope()) < 200e-6);
        }
    }
    const double rate = static_cast<double>(corrected) / decisions;
    CHECK(rate < 0.005);
}

// 100 ppm under the same fading misreadings: after 8 bursts it is significant in nearly every
// session, and its 99.73 % interval (Student's t at 7 degrees, 4.53 standard errors) holds the
// truth in all but about 0.27 % (measured 0.29 % over 20,000).
ULTRA_TEST(aRealOffsetUnderFadingBecomesSignificant) {
    sim::Random random(3);
    int found = 0;
    int outside = 0;
    constexpr int kSessions = 2000;
    for (int session = 0; session < kSessions; ++session) {
        ClockTracker tracker;
        for (std::size_t b = 0; b < ClockTracker::kWindowBursts; ++b)
            tracker.addBurst(burst(100.0, 8.0, random));
        found += tracker.significant() ? 1 : 0;
        outside += std::abs(tracker.slope() - 100e-6) < 4.53 * tracker.standardError() ? 0 : 1;
    }
    CHECK(found >= kSessions * 95 / 100);
    CHECK(outside < kSessions * 6 / 1000);
}

// A burst with one timed member gives no line; a line steeper than any card pair is a misreading;
// a middle member misread by 200 samples does not tilt its burst's line (the median slope).
ULTRA_TEST(misreadingsDoNotMoveTheModel) {
    ClockTracker tracker;
    const std::array<ClockPoint, 1> lone{{{.nominal = 0.0, .offset = 3.0}}};
    tracker.addBurst(lone);
    const std::array<ClockPoint, 2> steep{
        {{.nominal = 0.0, .offset = 0.0}, {.nominal = 165'888.0, .offset = 100.0}}};
    tracker.addBurst(steep);  // 603 ppm
    CHECK(tracker.bursts() == 0);
    for (int b = 0; b < 2; ++b) {
        std::array<ClockPoint, 3> points{};
        for (std::size_t k = 0; k < 3; ++k)
            points[k] = {.nominal = kNominal[k], .offset = 50e-6 * kNominal[k]};
        points[1].offset += 200.0;
        tracker.addBurst(points);
    }
    CHECK(tracker.bursts() == 2 && std::abs(tracker.slope() - 50e-6) < 1e-9);
}

// The model follows a session's recent bursts: eight at +100 ppm, then eight at -50 ppm.
ULTRA_TEST(theModelFollowsTheRecentBursts) {
    sim::Random random(4);
    ClockTracker tracker;
    for (std::size_t b = 0; b < ClockTracker::kWindowBursts; ++b)
        tracker.addBurst(burst(100.0, 0.5, random));
    for (std::size_t b = 0; b < ClockTracker::kWindowBursts; ++b)
        tracker.addBurst(burst(-50.0, 0.5, random));
    CHECK(tracker.bursts() == ClockTracker::kWindowBursts);
    CHECK(std::abs(tracker.ratio() - (1.0 - 50e-6)) < 1e-6);
}

}  // namespace ultra::sync

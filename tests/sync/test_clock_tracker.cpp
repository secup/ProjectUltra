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
// never trusted, nor two (Student's t at one degree of freedom is 236); the third burst at 100 ppm
// gives the ratio within 2 ppm.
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
// rarely significant (0.006 % over 20,000 sessions: the test takes the larger of two error
// estimates at the fewer degrees of freedom), and then by about a burst's slope noise (8 samples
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
// session (98.7 % over 20,000; 35 % by the fifth burst), and its 99.73 % interval (Student's t at
// 7 degrees, 4.53 standard errors) holds the truth in all but a few tenths of a percent.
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
// a middle member misread by 200 samples does not tilt its burst's line (it has no leverage on a
// line through three members evenly spaced; its residual is what the model weighs).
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

// A path switch moves one member: a last member 32 samples late is a 96 ppm slope to a 3-point
// line, and two bursts misread alike agree exactly (Codex's case). Their residuals (the middle
// member 10.7 samples off the line) keep them from being taken for drift, at two bursts or
// three, late last or late first; a true ramp with the same ends is drift from its third burst.
ULTRA_TEST(anEndpointOnALatePathIsNotDrift) {
    const auto line = [](std::array<double, 3> offsets) {
        std::array<ClockPoint, 3> points{};
        for (std::size_t k = 0; k < 3; ++k)
            points[k] = {.nominal = kNominal[k], .offset = offsets[k]};
        return points;
    };
    ClockTracker last;
    last.addBurst(line({0.0, 0.0, 32.0}));
    last.addBurst(line({3.0, 3.0, 35.0}));
    CHECK(!last.significant() && last.ratio() == 1.0);
    last.addBurst(line({1.0, 1.0, 33.0}));
    CHECK(!last.significant());
    ClockTracker first;
    first.addBurst(line({32.0, 0.0, 0.0}));
    first.addBurst(line({35.0, 3.0, 3.0}));
    first.addBurst(line({33.0, 1.0, 1.0}));
    CHECK(!first.significant());
    ClockTracker ramp;
    ramp.addBurst(line({0.0, 16.0, 32.0}));
    ramp.addBurst(line({3.0, 19.0, 35.0}));
    CHECK(!ramp.significant());
    ramp.addBurst(line({1.0, 17.0, 33.0}));
    CHECK(ramp.significant() && std::abs(ramp.slope() - 32.0 / kNominal[2]) < 1e-12);
}

// Bursts of two members have no residual: one cannot tell a switched path from drift, so they
// never correct, however many agree.
ULTRA_TEST(twoMemberBurstsNeverCorrect) {
    ClockTracker tracker;
    for (std::size_t b = 0; b < ClockTracker::kWindowBursts; ++b) {
        const std::array<ClockPoint, 2> pair{
            {{.nominal = 0.0, .offset = 0.0}, {.nominal = kNominal[1], .offset = 16.6}}};
        tracker.addBurst(pair);
    }
    CHECK(tracker.bursts() == ClockTracker::kWindowBursts && !tracker.significant());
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

// A read's drift span: the whole plausible pair before the model has an interval, then the slope's
// interval about its mean measured from wherever ratio() stands. Under 100 ppm the third burst
// makes it significant and the span shrinks to the interval: Student's t at two degrees of freedom
// (19.2) times the slope's standard error on AWGN (1.3 ppm), 25 ppm. Under no drift on fading
// ratio() stays 1, and the span still holds the slope's mean wherever it sits.
ULTRA_TEST(theRatioSpanCoversTheSlopesInterval) {
    sim::Random random(5);
    const ClockTracker fresh;
    CHECK(fresh.ratioSpan() == ClockTracker::kMaxPlausibleSlope);
    ClockTracker drifting;
    drifting.addBurst(burst(100.0, 0.5, random));
    CHECK(drifting.ratioSpan() == ClockTracker::kMaxPlausibleSlope);
    drifting.addBurst(burst(100.0, 0.5, random));
    drifting.addBurst(burst(100.0, 0.5, random));
    CHECK(drifting.significant());
    CHECK(drifting.ratioSpan() < 30e-6);
    CHECK(std::abs(drifting.ratio() - (1.0 + 100e-6)) <= drifting.ratioSpan());
    ClockTracker still;
    for (std::size_t b = 0; b < ClockTracker::kWindowBursts; ++b)
        still.addBurst(burst(0.0, 8.0, random));
    CHECK(!still.significant() && still.ratio() == 1.0);
    CHECK(std::abs(still.slope()) <= still.ratioSpan());
    CHECK(still.ratioSpan() <= ClockTracker::kMaxPlausibleSlope);
}

}  // namespace ultra::sync

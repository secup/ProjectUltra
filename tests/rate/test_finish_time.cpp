// The time to finish what a sender owes, in whole bursts (docs/design/rate.md, The end of the file
// is counted in bursts).

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "check.hpp"
#include "rate/finish_time.hpp"

namespace ultra::rate {

namespace {

constexpr double kMember = 1.25;
constexpr double kOverhead = 5.0;

// The seconds of one burst of n members.
constexpr double turn(std::size_t n) {
    return kOverhead + static_cast<double>(n) * kMember;
}

// Bursts that carry their frames and no copy.
RungBursts bursts(std::size_t window = 13) {
    RungBursts rung{.member_s = kMember, .overhead_s = kOverhead};
    for (std::size_t due = 1; due <= window; ++due)
        rung.fewest.push_back(due);
    return rung;
}

RungBursts atLeast(std::size_t members) {
    RungBursts rung = bursts();
    for (std::size_t& fewest : rung.fewest)
        fewest = std::max(fewest, members);
    return rung;
}

// first: one copy's failure; then each later one's, joined.
constexpr FrameSends sends(double first, double another) {
    return {.mean = 1.0 + first / (1.0 - another),
            .saved_by_copy = 0.0,
            .first_fails = first,
            .another_fails = another};
}

constexpr FrameSends kSure = sends(0.0, 0.0);

double fresh(const RungBursts& rung, const FrameSends& odds, std::size_t frames) {
    return finishSeconds(rung, odds, {.fresh = frames, .held = 0});
}

}  // namespace

// Frames that always decode take their windows' turns and their own air, however many.
ULTRA_TEST(lossFreeFramesTakeTheirWindows) {
    CHECK(fresh(bursts(), kSure, 0) == 0.0);
    CHECK_NEAR(fresh(bursts(), kSure, 13), turn(13), 1e-9);
    CHECK_NEAR(fresh(bursts(), kSure, 21), turn(13) + turn(8), 1e-9);
    CHECK_NEAR(fresh(bursts(), kSure, 40), 3 * turn(13) + turn(1), 1e-9);
    CHECK_NEAR(fresh(bursts(), kSure, 130), 10 * turn(13), 1e-9);
}

// The last burst is no shorter than the sender makes it, and its copies count: a frame failing half
// its copies, and half again joined, is lost in five slots once in 2^5.
ULTRA_TEST(theLastBurstHasItsFewestMembers) {
    CHECK_NEAR(fresh(atLeast(5), kSure, 2), turn(5), 1e-9);
    CHECK_NEAR(fresh(atLeast(13), kSure, 1), turn(13), 1e-9);
    CHECK_NEAR(fresh(atLeast(5), kSure, 15), turn(13) + turn(5), 1e-9);
    const FrameSends half = sends(0.5, 0.5);
    const double again = turn(5) / (1.0 - 1.0 / 32.0);
    CHECK_NEAR(fresh(atLeast(5), half, 1), turn(5) + again / 32.0, 1e-9);
}

// Frames the sender does not know arrived go again before any copy: nine of them and two frames
// that need a second copy fill eleven slots, and the copies the next two.
ULTRA_TEST(unreportedFramesTakeTheirSlots) {
    const FramesOwed two{.fresh = 2, .held = 0, .unreported = 9};
    CHECK_NEAR(finishSeconds(atLeast(5), kSure, two), turn(11), 1e-9);
    const FrameSends twice = sends(1.0, 0.0);
    CHECK_NEAR(finishSeconds(atLeast(5), twice, two), turn(13), 1e-9);
    CHECK_NEAR(fresh(atLeast(5), twice, 2), turn(5), 1e-9);
}

// A window of one: no copy to choose, so each frame is its own geometric wait.
ULTRA_TEST(aFrameAloneWaitsItsSends) {
    const FrameSends odds = sends(0.5, 0.25);
    CHECK_NEAR(fresh(bursts(1), odds, 1), turn(1) * odds.mean, 1e-9);
    CHECK_NEAR(finishSeconds(bursts(1), odds, {.fresh = 0, .held = 1}), turn(1) / 0.75, 1e-9);
    CHECK_NEAR(fresh(bursts(1), odds, 20), 20 * turn(1) * odds.mean, 1e-9);
}

// No end where a frame never decodes or the band has no such rung.
ULTRA_TEST(whatNeverDecodesNeverFinishes) {
    const FrameSends never{
        .mean = INFINITY, .saved_by_copy = 0.0, .first_fails = 0.5, .another_fails = 1.0};
    CHECK(std::isinf(fresh(bursts(), never, 1)));
    CHECK(std::isinf(fresh(RungBursts{}, kSure, 1)));
}

// A rung that needs every frame twice: half a window goes twice in one burst, a whole one takes
// two.
ULTRA_TEST(aShortTailRepeatsInItsOwnBurst) {
    const FrameSends twice = sends(1.0, 0.0);
    CHECK_NEAR(fresh(bursts(), twice, 6), turn(12), 1e-9);
    CHECK_NEAR(fresh(bursts(), twice, 13), 2 * turn(13), 1e-9);
    // The copies held decode with the next one: one turn.
    CHECK_NEAR(finishSeconds(bursts(), twice, {.fresh = 0, .held = 13}), turn(13), 1e-9);
}

}  // namespace ultra::rate

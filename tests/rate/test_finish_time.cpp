// The time to finish what a sender owes, in whole bursts (docs/design/rate.md, The end of the file
// is counted in bursts).

#include <cmath>
#include <cstddef>

#include "check.hpp"
#include "rate/finish_time.hpp"

namespace ultra::rate {

namespace {

constexpr double kMember = 1.25;
constexpr double kOverhead = 5.0;

constexpr RungTurns turns(double first_fails, double another_fails, std::size_t window = 13) {
    return {.window = window,
            .member_s = kMember,
            .overhead_s = kOverhead,
            .first_fails = first_fails,
            .another_fails = another_fails};
}

}  // namespace

// Frames that always decode take their windows' turns and their own air.
ULTRA_TEST(lossFreeFramesTakeTheirWindows) {
    CHECK(finishSeconds(turns(0.0, 0.0), {.fresh = 0, .held = 0}) == 0.0);
    CHECK_NEAR(finishSeconds(turns(0.0, 0.0), {.fresh = 13, .held = 0}), kOverhead + 13 * kMember,
               1e-9);
    CHECK_NEAR(finishSeconds(turns(0.0, 0.0), {.fresh = 21, .held = 0}),
               2 * kOverhead + 21 * kMember, 1e-9);
}

// A window of one: no repeat to choose, so each frame is its own geometric wait.
ULTRA_TEST(aFrameAloneWaitsItsSends) {
    const double turn = kOverhead + kMember;
    CHECK_NEAR(finishSeconds(turns(0.5, 0.25, 1), {.fresh = 1, .held = 0}),
               turn * (1.0 + 0.5 / 0.75), 1e-9);
    CHECK_NEAR(finishSeconds(turns(0.5, 0.25, 1), {.fresh = 0, .held = 1}), turn / 0.75, 1e-9);
    // Past the counted windows the rest runs at the same rate.
    CHECK_NEAR(finishSeconds(turns(0.5, 0.25, 1), {.fresh = 20, .held = 0}),
               20 * turn * (1.0 + 0.5 / 0.75), 1e-9);
    CHECK(std::isinf(finishSeconds(turns(0.5, 1.0), {.fresh = 1, .held = 0})));
}

// A rung that needs every frame twice: half a window goes twice in one burst, a whole one takes
// two.
ULTRA_TEST(aShortTailRepeatsInItsOwnBurst) {
    CHECK_NEAR(finishSeconds(turns(1.0, 0.0), {.fresh = 6, .held = 0}), kOverhead + 12 * kMember,
               1e-9);
    CHECK_NEAR(finishSeconds(turns(1.0, 0.0), {.fresh = 13, .held = 0}),
               2 * (kOverhead + 13 * kMember), 1e-9);
    // The copies held decode with the next one: one turn.
    CHECK_NEAR(finishSeconds(turns(1.0, 0.0), {.fresh = 0, .held = 13}), kOverhead + 13 * kMember,
               1e-9);
}

}  // namespace ultra::rate

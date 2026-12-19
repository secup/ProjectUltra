// The call's channel evidence is taken just before each frame (rx.md).
// The oldest frame still counts at the memory limit, even on fractional starts.
#include <cstddef>

#include "base/units.hpp"
#include "check.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_prior_choice.hpp"
#include "rx/prior_pool.hpp"

namespace ultra::rx {

namespace {

// A distinct delay step tags each frame's Doppler evidence.
phy::PriorEvidence frameAtDelayStep(std::size_t step) {
    phy::PriorEvidence frame;
    frame.delay.frames = 1.0;
    frame.doppler.at(step).frames = 1.0;
    return frame;
}

}  // namespace

ULTRA_TEST(aChannelSnapshotKeepsOnlyEarlierFramesWithinOneMinute) {
    PriorPool pool({.from = {1}, .to = {2}, .carriers = phy::kNarrowOfdm.carriers});
    constexpr double kMinute = 60.0 * kSampleRateHz;
    // The sample clock of a frame recovered between two stream samples.
    constexpr double kFirst = 0.25;
    constexpr double kEdge = kFirst + kMinute;
    constexpr double kNext = kEdge + 1.0;

    pool.add(kFirst, frameAtDelayStep(0));
    pool.add(kFirst + 1.0, frameAtDelayStep(1));
    pool.add(kEdge, frameAtDelayStep(2));
    CHECK(pool.size() == 3);

    // A snapshot for an earlier probe cannot see later reads.
    CHECK(pool.before(kFirst).delay.frames == 0.0);
    CHECK(pool.before(kFirst + 1.0).delay.frames == 1.0);
    const auto edge = pool.before(kEdge);
    CHECK(edge.delay.frames == 2.0);
    CHECK(edge.doppler[0].frames == 1.0);
    CHECK(edge.doppler[1].frames == 1.0);
    CHECK(edge.doppler[2].frames == 0.0);

    // Expiry also applies between commits, while the path has been quiet.
    const auto check_next = [](const phy::PriorEvidence& next) {
        CHECK(next.delay.frames == 2.0);
        CHECK(next.doppler[0].frames == 0.0);
        CHECK(next.doppler[1].frames == 1.0);
        CHECK(next.doppler[2].frames == 1.0);
    };
    check_next(pool.before(kNext));

    // Adding at the same instant prunes only the first frame. Its neighbour is exactly
    // one minute old, and the new frame cannot contribute to its own snapshot.
    pool.add(kNext, frameAtDelayStep(0));
    CHECK(pool.size() == 3);
    check_next(pool.before(kNext));

    constexpr double kReturn = kNext + kMinute + 1.0;
    CHECK(pool.before(kReturn).delay.frames == 0.0);
    pool.add(kReturn, frameAtDelayStep(0));
    CHECK(pool.size() == 1);
    CHECK(pool.before(kReturn + 1.0).delay.frames == 1.0);
}

}  // namespace ultra::rx

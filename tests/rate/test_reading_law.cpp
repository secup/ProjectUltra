// The share of a window that decodes (docs/design/rate.md): the steep curve at the mean of a
// steady window, each member's own on a fading one. The law is written out here, so its numbers do
// not move with the anchors.

#include <cmath>
#include <cstddef>
#include <vector>

#include "check.hpp"
#include "ofdm_controller_fixture.hpp"
#include "phy/ofdm.hpp"
#include "rate/reading_law.hpp"

namespace ultra::rate {
namespace {

constexpr ReadingLaw kLaw{.member = {.fifty_db = 2.7, .ten_db = 3.3},
                          .steady = {.fifty_db = 2.85, .ten_db = 3.02},
                          .noise_db2 = 0.09};

WindowShares shares(const ReadingLaw& law, std::vector<double> readings_db,
                    std::size_t missing = 0) {
    for (double& x : readings_db)
        x = std::pow(10.0, x / 10.0);
    return windowShares(law, readings_db, missing);
}

// `members` readings about `mean`, half of them `off` above it and half below.
std::vector<double> about(double mean, double off, std::size_t members) {
    std::vector<double> readings;
    readings.reserve(members);
    for (std::size_t i = 0; i < members; ++i)
        readings.push_back(i % 2 == 0 ? mean + off : mean - off);
    return readings;
}

}  // namespace

// A third of a dB either way decides nearly all or nearly nothing, whatever the noise of the single
// readings says. By hand at 3.2 dB: steady 0.986 of it at a share of 0.92, members 0.80 of it.
ULTRA_TEST(aSteadyWindowIsReadOnTheSteepCurve) {
    CHECK_NEAR(shares(kLaw, about(3.2, 0.3, 40)).once, 0.97, 0.01);
    CHECK(shares(kLaw, about(2.5, 0.3, 40)).once < 0.06);
    CHECK(decodeProbability(kLaw.member, 3.2) < 0.9);
    CHECK(decodeProbability(kLaw.member, 2.5) > 0.3);
}

// Half of them are gone, half decode; a pair decodes where one of its two stood high.
ULTRA_TEST(aFadingWindowIsReadMemberByMember) {
    const WindowShares fading = shares(kLaw, about(3.0, 4.0, 40));
    CHECK_NEAR(fading.once, 0.5, 0.01);
    CHECK_NEAR(fading.twice, 1.0 - (20.0 * 21.0 / 2.0) / (40.0 * 41.0 / 2.0), 0.03);
}

// Two readings leave the mean in doubt: the curve is wider than forty's, and the channel may fade.
ULTRA_TEST(twoReadingsSayLessThanForty) {
    CHECK(shares(kLaw, about(3.2, 0.3, 2)).once < shares(kLaw, about(3.2, 0.3, 40)).once - 0.02);
    CHECK(shares(kLaw, about(2.5, 0.3, 2)).once > shares(kLaw, about(2.5, 0.3, 40)).once + 0.02);
}

// One member in a short fade is read by itself: it raises nothing the others say.
ULTRA_TEST(oneLowReadingLeavesTheOthersSteady) {
    std::vector<double> readings = about(2.5, 0.1, 12);
    const double before = shares(kLaw, readings).once;
    readings.push_back(-3.0);
    CHECK(shares(kLaw, readings).once <= before);
}

// The highest of four lies 0.45 dB from their median, within three times the 0.3 dB of noise: all
// four go into the mean and the spread. By hand; read by itself it would leave 0.45.
ULTRA_TEST(aReadingWithinTheNoiseIsNotTakenApart) {
    CHECK_NEAR(shares(kLaw, {2.6, 2.7, 2.8, 3.2}).once, 0.4987, 1e-3);
}

// Two of them neither: they do not pass for a fading channel, on which half would decode.
ULTRA_TEST(twoLowReadingsLeaveTheOthersSteady) {
    std::vector<double> readings = about(2.5, 0.1, 11);
    const double before = shares(kLaw, readings).once;
    readings.insert(readings.end(), {-3.0, -3.0});
    CHECK(shares(kLaw, readings).once <= before);
}

// By hand: three readings, one far below them, and two members that left nothing.
ULTRA_TEST(aWindowWithEveryKindOfMember) {
    const WindowShares all = shares(kLaw, {2.3, 2.8, 3.0, -3.0}, 2);
    CHECK_NEAR(all.once, 0.200509827705, 1e-9);
    CHECK_NEAR(all.twice, 0.538761666333, 1e-9);
}

// A member that arrived as nothing decodes nothing, and its pair is what the other brings.
ULTRA_TEST(aSilentMemberLeavesItsPairTheOther) {
    const std::vector<double> readings = about(2.5, 0.0, 12);
    const WindowShares live = shares(kLaw, readings);
    const WindowShares all = shares(kLaw, readings, 1);
    CHECK_NEAR(all.once, 12.0 * live.once / 13.0, 1e-12);
    CHECK_NEAR(all.twice, (78.0 * live.twice + 12.0 * live.once) / 91.0, 1e-12);
    CHECK(shares(kLaw, {}, 3).twice == 0.0);
}

// 500 Hz is not measured this way yet: the member curve alone.
ULTRA_TEST(anUnmeasuredNoiseLeavesTheMembersCurve) {
    const ReadingLaw narrow = lawsOf(phy::kNarrowOfdm)[2];
    CHECK_NEAR(shares(narrow, std::vector(40, 3.3)).once, decodeProbability(narrow.member, 3.3),
               1e-12);
}

}  // namespace ultra::rate

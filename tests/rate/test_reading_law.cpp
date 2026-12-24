// The share of a window that decodes (docs/design/rate.md): the steep curve at the mean of a
// steady window, each member's own on a fading one.

#include <cstddef>
#include <cstdlib>
#include <optional>
#include <vector>

#include "check.hpp"
#include "ofdm_controller_fixture.hpp"
#include "phy/ofdm.hpp"
#include "rate/reading_law.hpp"

namespace ultra::rate {
namespace {

ReadingLaw rungSix() {
    return lawsOf(phy::kWideOfdm)[2];
}

double share(const ReadingLaw& law, const std::vector<double>& readings) {
    return decodedShare(law, readings, fadingShare(law, readings), readings.size());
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

// A third of a dB either way: rung 6 decodes nearly all or nearly nothing, whatever the noise of
// the single readings says.
ULTRA_TEST(aSteadyWindowIsReadOnTheSteepCurve) {
    const double noise = 0.3;
    const std::vector<double> over = about(3.2, noise, 40);
    const std::vector<double> under = about(2.5, noise, 40);
    CHECK(fadingShare(rungSix(), over) < 0.1);
    CHECK(share(rungSix(), over) > 0.95);
    CHECK(share(rungSix(), under) < 0.05);
    CHECK(decodeProbability(rungSix().member, 3.2) < 0.9);
    CHECK(decodeProbability(rungSix().member, 2.5) > 0.25);
}

ULTRA_TEST(aFadingWindowIsReadMemberByMember) {
    const std::vector<double> readings = about(3.0, 4.0, 40);
    CHECK(fadingShare(rungSix(), readings) > 0.99);
    CHECK_NEAR(share(rungSix(), readings), 0.5, 0.01);  // half of them are gone, half decode
}

// Two readings leave the mean in doubt: the curve is wider than forty's, and the channel may fade.
ULTRA_TEST(twoReadingsSayLessThanForty) {
    CHECK(share(rungSix(), about(3.2, 0.3, 2)) < share(rungSix(), about(3.2, 0.3, 40)) - 0.02);
    CHECK(share(rungSix(), about(2.5, 0.3, 2)) > share(rungSix(), about(2.5, 0.3, 40)) + 0.02);
    CHECK(fadingShare(rungSix(), std::vector{3.2}) > 0.5);
}

// A law without a noise of its own is the member curve alone.
ULTRA_TEST(aLawWithoutNoiseIsTheMembersCurve) {
    ReadingLaw narrow = lawsOf(phy::kNarrowOfdm)[2];
    narrow.steady = narrow.member;
    narrow.noise_db2 = 0.0;
    CHECK_NEAR(share(narrow, std::vector(40, 3.3)), decodeProbability(narrow.member, 3.3), 1e-12);
}

// The controller's window at 500 Hz: four bursts of two members, all eight readings. Four readings
// at rung 6's steady 50 % point still leave some room for fading, eight leave none.
ULTRA_TEST(theNarrowWindowIsEveryMemberOfFourBursts) {
    const std::optional<OfdmReducer> reducer = makeReducer(phy::kNarrowOfdm);
    CHECK(reducer.has_value());
    if (!reducer) return;
    OfdmControllerConfig narrow = config(kSix);
    narrow.geometry = phy::kNarrowOfdm;
    // The rate at rung 6 after two-member bursts read at these levels, oldest first.
    const auto rate_after = [&](const std::vector<double>& levels_db) {
        std::optional<OfdmController> controller = OfdmController::make(*reducer, narrow);
        if (!controller) std::abort();
        for (const double level_db : levels_db)
            (void)controller->burst(Burst(kSix, level_db, true, 2).view);
        return controller->expected(kSix);
    };
    const ReadingLaw six = lawsOf(phy::kNarrowOfdm)[2];
    const double at = 2.82;
    CHECK_NEAR(share(six, std::vector(4, at)), 0.52222, 1e-4);
    CHECK_NEAR(share(six, std::vector(8, at)), 0.5, 1e-9);
    CHECK_NEAR(rate_after({at, at, at, at}) / rateOf(kSix, 0.5, 1.0), 1.0, 2e-3);
    CHECK(rate_after({at, at}) / rateOf(kSix, 0.5, 1.0) > 1.01);

    CHECK_NEAR(rate_after({9.0, 1.5, 3.0, 3.5, 2.5}), rate_after({1.5, 3.0, 3.5, 2.5}), 1e-12);
    CHECK(rate_after({1.5, 3.0, 3.5, 2.5}) < 0.99 * rate_after({3.0, 3.5, 2.5}));
}

}  // namespace ultra::rate

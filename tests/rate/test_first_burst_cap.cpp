// The first burst's cap (docs/design/rate.md).
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

#include "check.hpp"
#include "rate/connect_pick.hpp"
#include "rate/first_burst.hpp"

namespace ultra::rate {

namespace {

constexpr FirstBurstTimes kTimes{.setup = 188000, .member = 60960, .failed = 384000};

int capOf(double snr_db, const FirstBurstTimes& times = kTimes) {
    const std::optional<RungCode> cap = firstBurstCap(Band::Wide, snr_db, times);
    return cap ? cap->value : 0;
}

}  // namespace

ULTRA_TEST(aWeakSignatureKeepsTheSetupFramesAndAStrongOneRaisesTheCap) {
    CHECK(capOf(0.0) == 0);
    CHECK(capOf(10.0) == 4);
    CHECK(capOf(20.0) > 4);
    int before = 0;
    for (int half_db = -20; half_db <= 80; ++half_db) {
        const int cap = capOf(0.5 * half_db);
        CHECK(cap >= before);
        before = cap;
    }
}

// Each rung is allowed by its own expected loss: the slowest against the setup, the rest against
// a member.
ULTRA_TEST(theCapIsWhereTheExpectedLossMeetsTheTimeSaved) {
    const double loss = 1.0 - firstBurstOdds(Band::Wide, 10.0, RungCode{4}).value_or(0.0);
    CHECK(loss > 0.0);
    const auto setup = static_cast<double>(kTimes.setup);
    auto times = kTimes;
    times.failed = static_cast<SampleTime>(setup / loss) - 1;
    CHECK(capOf(10.0, times) >= 4);
    times.failed += 2;
    CHECK(capOf(10.0, times) == 0);
    // The next rung, at its own threshold: a member's time.
    const double faster = 1.0 - firstBurstOdds(Band::Wide, 15.0, RungCode{5}).value_or(0.0);
    times = kTimes;
    times.failed = static_cast<SampleTime>(static_cast<double>(kTimes.member) / faster) - 1;
    CHECK(capOf(15.0, times) >= 5);
    times.failed += 2;
    CHECK(capOf(15.0, times) == 4);
    times = kTimes;
    times.member = 1;
    CHECK(capOf(20.0, times) == 4);
    for (const auto field :
         {&FirstBurstTimes::setup, &FirstBurstTimes::member, &FirstBurstTimes::failed}) {
        for (const SampleTime none : {0, -1}) {
            times = kTimes;
            times.*field = none;
            CHECK(capOf(30.0, times) == 0);
        }
    }
}

// The channel moves between the chirp and the burst: high odds fall, low odds rise.
ULTRA_TEST(theOddsAllowForTheReadingsSpread) {
    const RungCode rung{4};
    for (const double snr : {0.0, 12.0}) {
        const double sharp = connectOdds(Band::Wide, snr, rung).value_or(-1.0);
        const double spread = firstBurstOdds(Band::Wide, snr, rung).value_or(-1.0);
        CHECK(sharp > 0.5 ? spread < sharp : spread > sharp);
    }
    CHECK(std::abs(firstBurstOdds(Band::Wide, 10.0, rung).value_or(0.0) - 0.925477) < 1e-6);
    CHECK(std::abs(firstBurstOdds(Band::Wide, 60.0, rung).value_or(0.0) - 1.0) <
          1e-9);  // the weights' sum
}

ULTRA_TEST(noSignatureReadingNoFirstBurst) {
    CHECK(capOf(std::numeric_limits<double>::quiet_NaN()) == 0);
    CHECK(capOf(std::numeric_limits<double>::infinity()) == 0);
    CHECK(capOf(-std::numeric_limits<double>::infinity()) == 0);
}

}  // namespace ultra::rate

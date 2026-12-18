#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

#include "base/rung.hpp"
#include "check.hpp"
#include "rate/connect_pick.hpp"
#include "rate/decode_odds.hpp"
#include "rate/ladder_rate.hpp"

namespace ultra::rate {

namespace {

// Each rung twice the one below, as the ladder roughly runs.
constexpr LadderRate kFullRate =
    ladderOf([](RungCode rung) { return static_cast<double>(1U << (rung.value - 1U)); });

// A rung's odds on the Connect's chirp channel SNR, as the pick reads them.
double oddsAt(RungCode rung, double connect_db) {
    const std::optional<CarrierScale> scale = carrierScale(rung);
    const std::optional<DecodeCurve> curve = carrierCurve(rung);
    if (!scale || !curve) return 0.0;
    const std::optional<double> shift = chirpShiftDb(*scale);
    return shift ? curve->at(connect_db + *shift) : 0.0;
}

}  // namespace

// The pick is the rung of most full rate times odds: checked against every rung over the range a
// Connect is heard at.
ULTRA_TEST(thePickIsTheRungOfMostExpectedGoodput) {
    for (int half_db = -20; half_db <= 80; ++half_db) {
        const double db = 0.5 * half_db;
        const std::optional<RungCode> pick = connectPick(db, kFullRate);
        CHECK(pick.has_value());
        if (!pick) continue;
        const double picked = kFullRate[ladderIndex(*pick)] * oddsAt(*pick, db);
        for (const Rung& rung : kRungs)
            CHECK(kFullRate[ladderIndex(rung.code)] * oddsAt(rung.code, db) <= picked);
    }
}

// At the bottom of the measured grids (-20 dB, under the chirp's detection limit) the most robust
// rung; far above every curve the fastest; and the pick never falls as the Connect reads stronger
// on a ladder that doubles each rung. Further down the curves are extrapolations: rung 4's wider
// logistic tail overtakes rung 1's near -45 dB, a reading no heard chirp gives.
ULTRA_TEST(thePickRisesWithTheConnectsChirpSnr) {
    CHECK(connectPick(-20.0, kFullRate) == kRungs.front().code);
    CHECK(connectPick(80.0, kFullRate) == kRungs.back().code);
    std::size_t last = 0;
    for (int half_db = -20; half_db <= 80; ++half_db) {
        const std::optional<RungCode> pick = connectPick(0.5 * half_db, kFullRate);
        if (!pick) continue;
        CHECK(ladderIndex(*pick) >= last);
        last = ladderIndex(*pick);
    }
}

// The chirp reaches every rung's scale, each once: the pick weighs the whole ladder.
ULTRA_TEST(theChirpReachesEveryRungsScaleOnce) {
    for (const Rung& rung : kRungs) {
        const std::optional<CarrierScale> scale = carrierScale(rung.code);
        CHECK(scale.has_value() && carrierCurve(rung.code).has_value());
        if (!scale) continue;
        CHECK(chirpShiftDb(*scale).has_value());
        CHECK(std::ranges::count_if(kChirpShiftDb, [&](const ChirpShift& shift) {
                  return shift.target == *scale;
              }) == 1);
    }
    for (const ChirpShift& shift : kChirpShiftDb)
        CHECK(std::ranges::any_of(
            kRungs, [&](const Rung& rung) { return carrierScale(rung.code) == shift.target; }));
}

// A Connect without a chirp reading gives no pick: the call's configured rung stands.
ULTRA_TEST(noChirpReadingNoPick) {
    CHECK(!connectPick(-std::numeric_limits<double>::infinity(), kFullRate).has_value());
    CHECK(!connectPick(std::numeric_limits<double>::quiet_NaN(), kFullRate).has_value());
}

}  // namespace ultra::rate

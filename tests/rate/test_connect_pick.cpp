#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

#include "base/rung.hpp"
#include "check.hpp"
#include "rate/connect_pick.hpp"
#include "rate/decode_odds.hpp"
#include "rate/frame_sends.hpp"
#include "rate/ladder_rate.hpp"

namespace ultra::rate {

namespace {

// Each rung twice the one below, as the ladder roughly runs.
constexpr LadderRate kFullRate =
    ladderOf([](RungCode rung) { return static_cast<double>(1U << (rung.value - 1U)); });

// A rung's goodput on the Connect's chirp channel SNR: its full rate over the sends a frame takes,
// two joined copies reading twice the power.
double goodputAt(RungCode rung, double connect_db) {
    const double once = connectOdds(Band::Wide, connect_db, rung).value_or(0.0);
    const double joined =
        connectOdds(Band::Wide, connect_db + 10.0 * std::log10(2.0), rung).value_or(0.0);
    return kFullRate[ladderIndex(rung)] / frameSends(1.0 - once, 1.0 - joined).mean;
}

}  // namespace

// The pick is the rung of most goodput: checked against every rung over the range a
// Connect is heard at.
ULTRA_TEST(thePickIsTheRungOfMostExpectedGoodput) {
    for (int half_db = -20; half_db <= 80; ++half_db) {
        const double db = 0.5 * half_db;
        const std::optional<RungCode> pick = connectPick(Band::Wide, db, kFullRate);
        CHECK(pick.has_value());
        if (!pick) continue;
        const double picked = goodputAt(*pick, db);
        for (const Rung& rung : kRungs)
            CHECK(goodputAt(rung.code, db) <= picked);
    }
}

// At the bottom of the measured grids (-20 dB, under the chirp's detection limit) the most robust
// rung; far above every curve the fastest; and the pick never falls as the Connect reads stronger
// on a ladder that doubles each rung. Further down the curves are extrapolations: rung 4's wider
// logistic tail overtakes rung 1's near -45 dB, a reading no heard chirp gives.
ULTRA_TEST(thePickRisesWithTheConnectsChirpSnr) {
    CHECK(connectPick(Band::Wide, -20.0, kFullRate) == kRungs.front().code);
    CHECK(connectPick(Band::Wide, 80.0, kFullRate) == kRungs.back().code);
    std::size_t last = 0;
    for (int half_db = -20; half_db <= 80; ++half_db) {
        const std::optional<RungCode> pick = connectPick(Band::Wide, 0.5 * half_db, kFullRate);
        if (!pick) continue;
        CHECK(ladderIndex(*pick) >= last);
        last = ladderIndex(*pick);
    }
}

// The chirp reaches every rung's scale, each once: the pick weighs the whole ladder.
ULTRA_TEST(theChirpReachesEveryRungsScaleOnce) {
    for (const Rung& rung : kRungs) {
        const std::optional<CarrierScale> scale = carrierScale(rung.code);
        CHECK(scale.has_value() && carrierCurve(Band::Wide, rung.code).has_value());
        if (!scale) continue;
        CHECK(chirpShiftDb(Band::Wide, *scale).has_value());
        CHECK(std::ranges::count_if(kChirpShiftDb, [&](const ChirpShift& shift) {
                  return shift.target == *scale;
              }) == 1);
    }
    for (const ChirpShift& shift : kChirpShiftDb)
        CHECK(std::ranges::any_of(
            kRungs, [&](const Rung& rung) { return carrierScale(rung.code) == shift.target; }));
}

// A Connect without a chirp reading gives no pick and no odds: the call's configured rung stands.
ULTRA_TEST(noChirpReadingNoPick) {
    CHECK(
        !connectPick(Band::Wide, -std::numeric_limits<double>::infinity(), kFullRate).has_value());
    CHECK(
        !connectPick(Band::Wide, std::numeric_limits<double>::quiet_NaN(), kFullRate).has_value());
    for (const Rung& rung : kRungs)
        CHECK(!connectOdds(Band::Wide, std::numeric_limits<double>::quiet_NaN(), rung.code)
                   .has_value());
}

// Every rung's member odds are a probability that never falls as the Connect reads stronger, on
// the carrier curve at the rung's chirp shift (a short payload's pick weighs them per rung).
ULTRA_TEST(eachRungsOddsRiseWithTheConnectsChirpSnr) {
    for (const Rung& rung : kRungs) {
        const std::optional<CarrierScale> scale = carrierScale(rung.code);
        const std::optional<DecodeCurve> curve = carrierCurve(Band::Wide, rung.code);
        CHECK(scale && curve);
        if (!scale || !curve) continue;
        const std::optional<double> shift = chirpShiftDb(Band::Wide, *scale);
        double last = 0.0;
        for (int half_db = -20; half_db <= 80; ++half_db) {
            const double db = 0.5 * half_db;
            const std::optional<double> odds = connectOdds(Band::Wide, db, rung.code);
            CHECK(odds && shift && *odds == curve->at(db + *shift));
            if (!odds) continue;
            CHECK(*odds >= 0.0 && *odds <= 1.0 && *odds >= last);
            last = *odds;
        }
    }
}

}  // namespace ultra::rate

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

#include "base/rung.hpp"
#include "check.hpp"
#include "rate/decode_odds.hpp"
#include "rate/short_answer.hpp"

namespace ultra::rate {

namespace {

// Each robust rung's goodput when every frame decodes: twice the rung below's (rung 2 carries the
// spread block in half rung 1's slot).
constexpr double fullRate(RungCode rung) {
    return static_cast<double>(1U << (rung.value - 1U));
}
constexpr LadderRate kFullRate = ladderOf(fullRate);

CallReading spreadCall(double information, std::size_t air_bits) {
    return {.modulation = Modulation::Spread, .bit_information = information, .air_bits = air_bits};
}

// The odds of a spread frame of `information` at `rung`, through rung's own curves.
double oddsAt(double information, RungCode rung) {
    return decodeOdds({.rung = rung,
                       .bit_information = information,
                       .carrier_snr_db = -std::numeric_limits<double>::infinity(),
                       .decoded = false},
                      rung);
}

}  // namespace

// The bound takes 1.645 / (2 sqrt(N)) off the reading: 0.055 for the 224-bit call, 0.045 for the
// 336-bit one, and never goes below no information.
ULTRA_TEST(theLowerBoundShrinksWithTheFramesBits) {
    CHECK_NEAR(0.6 - lowerBitInformation(spreadCall(0.6, 224)), 0.055, 5e-4);
    CHECK_NEAR(0.6 - lowerBitInformation(spreadCall(0.6, 336)), 0.045, 5e-4);
    CHECK(lowerBitInformation(spreadCall(0.01, 224)) == 0.0);
}

// A clear call names spread R3/7: at its bound rung 2 decodes for sure, at twice rung 1's rate.
ULTRA_TEST(aClearCallNamesTheFasterSpreadRung) {
    CHECK(shortAnswerRung(spreadCall(0.9, 224), kFullRate) == RungCode{2});
}

// 0.49 bits per coded bit, taken at face value, favours rung 2 (its odds 0.69 at twice the rate
// beat rung 1's certain decode). A 224-bit frame cannot tell that from 0.435, where rung 2's odds
// are 0.29: the answer names rung 1. A long enough reading of the same value names rung 2.
ULTRA_TEST(aMarginalCallNamesTheRobustRungUntilItsReadingIsLongEnough) {
    CHECK(2.0 * oddsAt(0.49, RungCode{2}) > oddsAt(0.49, RungCode{1}));
    CHECK(shortAnswerRung(spreadCall(0.49, 224), kFullRate) == RungCode{1});
    CHECK(shortAnswerRung(spreadCall(0.49, 1000000), kFullRate) == RungCode{2});
}

// A call read with almost nothing still gets a rung: the most robust.
ULTRA_TEST(aWeakCallNamesTheMostRobustRung) {
    CHECK(shortAnswerRung(spreadCall(0.1, 224), kFullRate) == RungCode{1});
    CHECK(shortAnswerRung(spreadCall(0.0, 336), kFullRate) == RungCode{1});
}

// DQPSK is not the call's modulation: however fast, the answer never names it (the controller
// climbs there on DATA readings).
ULTRA_TEST(theAnswerNamesOnlyTheCallsOwnModulation) {
    const LadderRate dqpsk_fastest =
        ladderOf([](RungCode rung) { return rung == RungCode{3} ? 1e9 : 1.0; });
    CHECK(shortAnswerRung(spreadCall(0.99, 336), dqpsk_fastest) != RungCode{3});
}

// The short call's codes: 224 when the signature's reading reaches 0.714 + kShortCodeGap, else
// 336; whatever the options' order. kMarginZ plays no part (the answer's rung is its decision).
ULTRA_TEST(theNextFramesCodeIsTheShortestTheReadingAssures) {
    const std::array<CodeOption, 2> codes{CodeOption{.info_bits = 160, .air_bits = 224},
                                          CodeOption{.info_bits = 160, .air_bits = 336}};
    const std::array<CodeOption, 2> reversed{codes[1], codes[0]};
    const auto heard = [](double information) {
        return CallReading{
            .modulation = Modulation::Spread, .bit_information = information, .air_bits = 196};
    };
    const double fast = 160.0 / 224.0 + kShortCodeGap;
    CHECK(shortControlCode(heard(fast + 0.001), codes) == 0);
    CHECK(shortControlCode(heard(fast + 0.001), reversed) == 1);
    CHECK(shortControlCode(heard(fast - 0.001), codes) == 1);
    CHECK(shortControlCode(heard(0.0), reversed) == 0);  // none assured: the most robust
}

}  // namespace ultra::rate

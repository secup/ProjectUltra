#include <algorithm>
#include <optional>

#include "check.hpp"
#include "ofdm_controller_fixture.hpp"
#include "rate/decode_odds.hpp"

namespace ultra::rate {

namespace {

// Two copies heard at one carrier SNR, joined, by hand: 3 dB more, or two tries.
double twiceAt(const DecodeCurve& curve, double carrier_db) {
    const double miss = 1.0 - curve.at(carrier_db);
    return std::max(1.0 - miss * miss, curve.at(carrier_db + kTwoCopiesDb));
}

}  // namespace

// Below rung 4 the OFDM side weighs the robust rungs from each member's carrier SNR (rate.md, The
// crossing and the connect pick): a burst nothing OFDM would carry, whose members' LTS reads spread
// R3/7 six widths over its x50 on the pair's curve, drops across to spread; DQPSK, which no
// OFDM reading reaches (the held-out check refused the pair), reads nothing. A member whose LTS the
// meter reads none (below its resolution) casts no vote across, so half the members without one
// leave spread's odds as they were; the burst with none at all, alone, never drops: no evidence is
// never a drop.
ULTRA_TEST(aDeadOfdmBurstDropsAcrossOnItsCarrierSnr) {
    const RungCode four = kOfdmRungCodes.front();
    const std::optional<DecodeCurve> spread = carriedCurve(Band::Wide, four, RungCode{2});
    CHECK(spread.has_value());
    if (!spread) return;
    const double carrier = spread->x50 + 6.0 * spread->width;
    auto controller = controllerFor(config(four));
    Burst dead(four, -20.0, false);
    for (OfdmSlot& slot : dead.slots)
        slot.carrier_snr_db = carrier;
    const RungCode wish = controller.burst(dead.view);
    CHECK(wish.value >= 1 && wish.value <= 2);
    CHECK_NEAR(controller.expected(RungCode{2}),
               rateOf(RungCode{2}, spread->at(carrier), twiceAt(*spread, carrier)), 1e-9);
    CHECK(controller.expected(RungCode{3}) == 0.0);
    auto halved = controllerFor(config(four));
    Burst half(four, -20.0, false);
    for (std::size_t i = 0; i < half.slots.size(); i += 2)
        half.slots[i].carrier_snr_db = carrier;
    CHECK(halved.burst(half.view) == wish);
    CHECK_NEAR(halved.expected(RungCode{2}), controller.expected(RungCode{2}), 1e-9);
    auto blind = controllerFor(config(four));
    const Burst unheard(four, -20.0, false);
    CHECK(blind.burst(unheard.view) == kNoRung);
    CHECK(blind.expected(RungCode{3}) == 0.0);
}

// A window whose members were read at two rungs, the later much the stronger: joined, the pair is
// worth at least a try of each, not its power on the wider curve.
ULTRA_TEST(aWeakMemberNeverMakesAStrongerOneWorthLess) {
    const RungCode one{1};
    const std::optional<DecodeCurve> weak = carriedCurve(Band::Wide, RungCode{8}, one);
    const std::optional<DecodeCurve> strong = carriedCurve(Band::Wide, RungCode{5}, one);
    CHECK(strong && weak);
    if (!strong || !weak) return;
    auto controller = controllerFor(config(RungCode{8}));
    const auto hear = [&](RungCode rung, double carrier_db) {
        Burst burst(rung, -20.0, true, 1);
        burst.slots.front().carrier_snr_db = carrier_db;
        (void)controller.burst(burst.view);
    };
    hear(RungCode{8}, -25.0);
    hear(RungCode{5}, -9.0);
    const double a = weak->at(-25.0);
    const double b = strong->at(-9.0);
    CHECK(a < 0.1 && b > 0.75);
    const double pairs = twiceAt(*weak, -25.0) + twiceAt(*strong, -9.0) + (a + b - a * b);
    CHECK_NEAR(controller.expected(one), rateOf(one, (a + b) / 2.0, pairs / 3.0), 1e-9);
}

// A burst whose members' LTS all read none says nothing of the robust rungs: alone it never drops,
// and after a burst with one robust vote that vote stands. One reading among thirteen members
// carries the burst's robust odds; announced members rx never reported failed and left no copy:
// with one read of three announced, a third decode alone and three of the six pairs can.
ULTRA_TEST(aBurstWithoutAReadingAddsNoRobustEvidence) {
    const RungCode four = kOfdmRungCodes.front();
    const std::optional<DecodeCurve> spread = carriedCurve(Band::Wide, four, RungCode{2});
    CHECK(spread.has_value());
    if (!spread) return;
    const double carrier = spread->x50 + 6.0 * spread->width;
    const double once = spread->at(carrier);
    const double joined = twiceAt(*spread, carrier);
    const double one = rateOf(RungCode{2}, once, joined);
    auto controller = controllerFor(config(four));
    Burst voted(four, -20.0, false);
    voted.slots.front().carrier_snr_db = carrier;
    const RungCode wish = controller.burst(voted.view);
    CHECK(wish.value >= 1 && wish.value <= 2);
    CHECK_NEAR(controller.expected(RungCode{2}), one, 1e-9);
    const Burst blind(four, -20.0, false);
    CHECK(controller.burst(blind.view) == wish);
    CHECK_NEAR(controller.expected(RungCode{2}), one, 1e-9);
    auto alone = controllerFor(config(four));
    CHECK(alone.burst(blind.view) == kNoRung);
    auto erased = controllerFor(config(four));
    Burst few(four, -20.0, false, 1);
    few.slots.front().carrier_snr_db = carrier;
    few.view.announced = 3;
    erased.burst(few.view);
    CHECK_NEAR(erased.expected(RungCode{2}),
               rateOf(RungCode{2}, once / 3.0, (joined + 2.0 * once) / 6.0), 1e-9);
}

// A robust vote lives as long as its burst's place in the window: bursts without a reading after it
// neither add to it nor dilute it, and once it has left, a blind window never drops.
ULTRA_TEST(aRobustVoteLivesFourBursts) {
    const RungCode four = kOfdmRungCodes.front();
    auto controller = controllerFor(config(four));
    Burst voted(four, 0.0, true);
    voted.slots.front().carrier_snr_db = 0.0;
    (void)controller.burst(voted.view);
    const double vote = controller.expected(RungCode{2});
    CHECK(vote > 0.0);
    const Burst blind(four, -20.0, false);
    for (std::size_t i = 1; i < kOfdmWindowBursts; ++i) {
        const RungCode wish = controller.burst(blind.view);
        CHECK_NEAR(controller.expected(RungCode{2}), vote, 1e-9);
        if (i >= 2) CHECK(wish.value >= 1 && wish.value <= 2);  // rung 4 is dead: across
    }
    CHECK(controller.burst(blind.view) == kNoRung);
    CHECK(controller.expected(RungCode{2}) == 0.0);
}

}  // namespace ultra::rate

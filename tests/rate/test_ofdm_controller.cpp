// The OFDM controller (docs/design/rate.md, The OFDM controller): per burst, decode odds at every
// rung from the reducer's equivalent SNR and the AWGN anchors; up one rung on an eligible burst
// and a positive lower bound, down any depth on a positive mean surplus, hold otherwise.

#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>

#include "base/rung.hpp"
#include "check.hpp"
#include "ofdm_awgn_thresholds.hpp"
#include "ofdm_controller_fixture.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rate/ofdm_anchors.hpp"
#include "rate/ofdm_controller.hpp"
#include "rate/ofdm_reducer.hpp"
#include "rate/ofdm_rung_model.hpp"

namespace ultra::rate {

// 500 Hz holds a lone frame's thresholds. Wideband's are the reading's own, whose estimate already
// carries the loss those thresholds hold: every one lies under them, by less than a dB.
ULTRA_TEST(theAnchorsAreTheirMeasurements) {
    for (std::size_t i = 0; i < kOfdmRungs; ++i) {
        const auto rung = kOfdmRungCodes[i].value;
        constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
        const double under = test::awgnThresholdDb(phy::kWideOfdm, rung, false).value_or(kNaN) -
                             kWideOfdmAnchors[i].fifty_db;
        CHECK(under > 0.0 && under < 1.0);
        CHECK(kNarrowOfdmAnchors[i].fifty_db ==
              test::awgnThresholdDb(phy::kNarrowOfdm, rung, false).value_or(kNaN));
        CHECK(kWideOfdmAnchors[i].ten_db > kWideOfdmAnchors[i].fifty_db);
        CHECK(kNarrowOfdmAnchors[i].ten_db > kNarrowOfdmAnchors[i].fifty_db);
    }
    const OfdmAnchor& a = kWideOfdmAnchors.front();
    CHECK(std::abs(decodeProbability(a, a.fifty_db) - 0.5) < 1e-12);
    CHECK(std::abs(decodeProbability(a, a.ten_db) - 0.9) < 1e-12);
}

ULTRA_TEST(aFlatChannelRoundTripsToItsOwnOdds) {
    const OfdmReducer& reducer = wideReducer();
    auto controller = controllerFor(config(kSix));
    const Burst burst(kSix, 6.0, true);
    (void)controller.burst(burst.view);
    for (std::size_t i = 0; i < kOfdmRungs; ++i) {
        const double x = reducer.equivalent(flat(6.0), kOfdmRungCodes[i]).db;
        CHECK(std::abs(x - 6.0) < 1e-6);
        const double expected =
            rateOf(kOfdmRungCodes[i], decodeProbability(kWideOfdmAnchors[i], 6.0),
                   decodeProbability(kWideOfdmAnchors[i], 6.0 + kTwoCopiesDb));
        CHECK(std::abs(controller.expected(kOfdmRungCodes[i]) - expected) < 1e-9 * (1 + expected));
    }
}

ULTRA_TEST(memberOddsIsTheAnchorsCurveOrNothing) {
    const auto odds = memberOdds(wideReducer(), kWideOfdmAnchors, flat(4.0));
    CHECK(odds.has_value());
    for (std::size_t i = 0; odds && i < kOfdmRungs; ++i)
        CHECK(std::abs((*odds)[i] - decodeProbability(kWideOfdmAnchors[i], 4.0)) < 1e-6);
    CHECK(!memberOdds(wideReducer(), kWideOfdmAnchors, phy::MemberInformation{}).has_value());
    CHECK(!memberLogits(wideReducer(), kWideOfdmAnchors, phy::MemberInformation{}).has_value());
    // Far above the anchors the probability rounds to exactly 1; the logit stays finite (a
    // saturated reading is the curve's bounded top, CurveLimit::High).
    const auto strong = memberLogits(wideReducer(), kWideOfdmAnchors, flat(30.0));
    CHECK(strong.has_value());
    for (std::size_t i = 0; strong && i < kOfdmRungs; ++i) {
        const double x = wideReducer().equivalent(flat(30.0), kOfdmRungCodes[i]).db;
        CHECK(std::isfinite((*strong)[i]));
        CHECK(std::abs((*strong)[i] - decodeLogit(kWideOfdmAnchors[i], x)) < 1e-9);
    }
    CHECK(decodeProbability(kWideOfdmAnchors.front(), 30.0) == 1.0);
}

// The burst reads every rung alike: it climbs to the best at once, however far.
ULTRA_TEST(aStrongEligibleBurstClimbsToTheBestRungAtOnce) {
    auto controller = controllerFor(config(kSix));
    CHECK(controller.burst(Burst(kSix, 25.0, true).view) == RungCode{13});
    auto lower = controllerFor(config(kSix));
    CHECK(lower.burst(Burst(kSix, 8.0, true).view) == RungCode{8});  // 9 decodes from 9.1 dB
}

// A change's cost is time the link would have spent at the new rung: priced at U_r, not U_s. With
// C between the two pricings' break-evens a climb holds; at the incumbent's price it would climb.
ULTRA_TEST(aClimbsCostIsPricedAtTheNewRungsRate) {
    auto c = config(kSix);
    const double r6 = c.full_rate[ladderIndex(kSix)];
    const double r7 = c.full_rate[ladderIndex(RungCode{7})];
    CHECK(r7 > r6);
    c.policy.cost.up_s = c.policy.horizon_s * (r7 - r6) / ((r6 + r7) / 2.0);
    auto controller = controllerFor(c);
    const Burst strong(kSix, kSevenDb, true);  // p ~ 1 at 6 and 7
    CHECK(controller.burst(strong.view) == kNoRung);
    c.policy.cost.up_s *= 0.9 * r6 / ((r6 + r7) / 2.0);  // below the U_r break-even: it climbs
    auto cheaper = controllerFor(c);
    CHECK(cheaper.burst(strong.view) == RungCode{7});
}

ULTRA_TEST(withNothingToRepayAChangeTheControllerHolds) {
    auto c = config(kSix);
    c.policy.horizon_s = 0.0;  // every surplus is then minus its cost
    auto controller = controllerFor(c);
    const Burst strong(kSix, kSevenDb, true);
    CHECK(controller.burst(strong.view) == kNoRung);  // hold: no wish
    const Burst faded(kSix, 2.0, false);
    CHECK(controller.burst(faded.view) == kNoRung);
    c.policy.cost.up_s = kInf;
    CHECK(!OfdmController::make(wideReducer(), c).has_value());  // a cost is finite
}

ULTRA_TEST(aLostDescriptorNeverClimbsAndAddsNothing) {
    auto controller = controllerFor(config(kSix));
    Burst strong(kSix, kSevenDb, true);
    strong.view.descriptor = std::nullopt;
    CHECK(controller.burst(strong.view) == kNoRung);
    CHECK(std::isnan(controller.expected(kSix)));
    Burst unproven(RungCode{7}, 25.0, false);  // nothing accepted: nothing proven, nothing settles
    unproven.view.descriptor = std::nullopt;
    CHECK(controller.burst(unproven.view) == kNoRung);
    CHECK(controller.settled() == kSix);
}

// A drop 8 -> 5 commanded and applied, then 5's descriptor lost
// with a member accepted at 5. Holding 8 would measure the next wish from a rung the sender left.
ULTRA_TEST(aLostDescriptorWithAnAcceptedMemberSettlesWhereItWasRead) {
    auto controller = controllerFor(config(RungCode{8}));
    const Burst faded(RungCode{8}, 2.0, false);
    CHECK(controller.burst(faded.view) == RungCode{5});
    Burst proven(RungCode{5}, 25.0, true);
    proven.view.descriptor = std::nullopt;
    CHECK(controller.burst(proven.view) == kNoRung);
    CHECK(controller.settled() == RungCode{5});
    // A sender's own step-down seen only through its members: the next climb is from 4.
    Burst lower(RungCode{4}, 25.0, true);
    lower.view.descriptor = std::nullopt;
    CHECK(controller.burst(lower.view) == kNoRung);
    CHECK(controller.settled() == RungCode{4});
    const Burst strong(RungCode{4}, 2.0, true);
    CHECK(controller.burst(strong.view) == RungCode{5});
}

ULTRA_TEST(aBurstWithoutAnAcceptedMemberNeverClimbs) {
    auto controller = controllerFor(config(kSix));
    const Burst unaccepted(kSix, 25.0, false);
    CHECK(controller.burst(unaccepted.view) == kNoRung);
    CHECK(!std::isnan(controller.expected(kSix)));  // its readings still count
}

ULTRA_TEST(anAllInvalidBurstNeverClimbsOnAnOlderWindow) {
    auto controller = controllerFor(config(kSix));
    const Burst unaccepted(kSix, kSevenDb, false);
    CHECK(controller.burst(unaccepted.view) == kNoRung);
    Burst invalid(kSix, kSevenDb, true);
    for (OfdmSlot& slot : invalid.slots)
        slot.information = phy::MemberInformation{};  // NaN everywhere: no reading
    invalid.view.announced = 0;
    CHECK(controller.burst(invalid.view) == kNoRung);
    const Burst strong(kSix, kSevenDb, true);
    CHECK(controller.burst(strong.view) == RungCode{7});
}

ULTRA_TEST(aFadeDropsBelowMoreThanOneRungAtOnce) {
    auto controller = controllerFor(config(RungCode{10}));
    const Burst faded(RungCode{10}, 2.0, false);
    const RungCode wish = controller.burst(faded.view);
    CHECK(indexOf(wish) + 1 < indexOf(RungCode{10}));
    CHECK(wish == RungCode{5});  // the best rung at 2 dB: rung 5's odds ~1, rung 6's ~0
}

ULTRA_TEST(anAnnouncedMemberRxNeverReportedIsAFailureAtEveryRung) {
    auto controller = controllerFor(config(kSix));
    Burst one(kSix, 25.0, true, 1);
    one.view.announced = 4;
    (void)controller.burst(one.view);
    // One copy in four decodes; of the ten pairs, the four that hold the one read.
    CHECK_NEAR(controller.expected(kSix), rateOf(kSix, 0.25, 0.4), 1e-9);
}

// Climb 6 -> 7, a lost descriptor with nothing accepted, 7 confirmed with nothing accepted, then a
// strong burst back at 6: the wish after it.
RungCode afterAFailedClimb(double retry_up_s) {
    auto c = config(kSix);
    c.policy.cost.retry_up_s = retry_up_s;
    auto controller = controllerFor(c);
    const Burst strong(kSix, kSevenDb, true);
    CHECK(controller.burst(strong.view) == RungCode{7});
    Burst lost(RungCode{7}, 0.0, false);
    lost.view.descriptor = std::nullopt;
    CHECK(controller.burst(lost.view) == kNoRung);
    CHECK(controller.settled() == kSix);          // nothing proven yet
    const Burst dead(RungCode{7}, -10.0, false);  // confirmed at 7, nothing accepted
    CHECK(controller.burst(dead.view) != RungCode{8});
    CHECK(controller.settled() == RungCode{7});
    const Burst back(kSix, kSevenDb, true);
    return controller.burst(back.view);
}

ULTRA_TEST(aFailedClimbRestartsTheWindowAndPaysTheRetryCost) {
    CHECK(afterAFailedClimb(1e6) == kNoRung);      // 7 again costs the retry: hold
    CHECK(afterAFailedClimb(5.0) == RungCode{7});  // at the ordinary cost it would climb
}

// What failed at 7 is no cheaper at 8: the retry's cost holds for every rung from the failed one
// up, until one of them carries.
ULTRA_TEST(aRungAboveAFailedClimbPaysTheRetryCostToo) {
    auto c = config(kSix);
    c.policy.cost.retry_up_s = 1e6;
    auto controller = controllerFor(c);
    (void)controller.burst(Burst(kSix, kSevenDb, true).view);
    (void)controller.burst(Burst(RungCode{7}, -10.0, false).view);  // the climb fails
    CHECK(controller.burst(Burst(kSix, 25.0, true).view) == kNoRung);
    (void)controller.burst(Burst(RungCode{8}, 25.0, true).view);  // 8 carries
    CHECK(controller.burst(Burst(kSix, 25.0, true).view).value > 7);
}

// A second failure higher up does not make the first rung ordinary again.
ULTRA_TEST(theLowestFailedRungStands) {
    auto c = config(kSix);
    c.policy.cost.retry_up_s = 1e6;
    auto controller = controllerFor(c);
    for (const std::uint8_t failed : {std::uint8_t{7}, std::uint8_t{8}}) {
        (void)controller.burst(Burst(kSix, kSevenDb, true).view);
        (void)controller.burst(Burst(RungCode{failed}, -10.0, false).view);
    }
    CHECK(controller.burst(Burst(kSix, kSevenDb, true).view) == kNoRung);
}

// Active again after the robust side (rate.md, The crossing and the connect pick): the entered rung
// is settled and nothing is weighed until the side's own bursts come.
ULTRA_TEST(enteringAgainSettlesTheRungWithAnEmptyWindow) {
    auto controller = controllerFor(config(kSix));
    const Burst strong(kSix, kSevenDb, true);
    CHECK(controller.burst(strong.view) == RungCode{7});
    controller.enter(RungCode{4});
    CHECK(controller.settled() == RungCode{4});
    CHECK(std::isnan(controller.expected(RungCode{4})));
}

ULTRA_TEST(aSendersOwnStepDownSettlesTheLowerRung) {
    auto controller = controllerFor(config(RungCode{8}));
    const Burst lower(RungCode{7}, 3.0, false);
    (void)controller.burst(lower.view);
    CHECK(controller.settled() == RungCode{7});
}

ULTRA_TEST(aControllerNeedsAnchorsAnOfdmRungAndSaneNumbers) {
    CHECK(!OfdmController::make(wideReducer(), config(RungCode{1})).has_value());
    auto c = config(kSix);
    c.policy.horizon_s = -1.0;
    CHECK(!OfdmController::make(wideReducer(), c).has_value());
    c = config(kSix);
    c.policy.bound[2] = std::numeric_limits<double>::quiet_NaN();
    CHECK(!OfdmController::make(wideReducer(), c).has_value());
    c = config(kSix, {kInf, kInf, kInf, kInf});
    auto never = controllerFor(c);
    const Burst strong(kSix, kSevenDb, true);
    CHECK(never.burst(strong.view) == kNoRung);  // an infinite bound forbids every climb
}

}  // namespace ultra::rate

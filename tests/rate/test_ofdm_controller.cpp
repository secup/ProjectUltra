// The OFDM controller (docs/design/rate.md, The OFDM controller): per burst, decode odds at every
// rung from the reducer's equivalent SNR and the AWGN anchors; up one rung on an eligible burst
// and a positive lower bound, down any depth on a positive mean surplus, hold otherwise.

#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <limits>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "ofdm_awgn_thresholds.hpp"
#include "phy/constellation.hpp"
#include "phy/information_curve.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rate/ofdm_anchors.hpp"
#include "rate/ofdm_controller.hpp"
#include "rate/ofdm_reducer.hpp"
#include "rate/ofdm_rung_model.hpp"

namespace ultra::rate {

namespace {

// The controller works in log odds. Its AWGN anchors specify ordinary probabilities.
double decodeProbability(const OfdmAnchor& anchor, double x_db) {
    return 1.0 / (1.0 + std::exp(-decodeLogit(anchor, x_db)));
}

constexpr double kInf = std::numeric_limits<double>::infinity();

// Flat power tables: equivalent() inverts each target's own curve, which the powers do not touch.
std::optional<OfdmReducer> makeReducer(const phy::OfdmGeometry& g) {
    static const std::vector<double> ones(g.carriers, 1.0);
    static const std::vector<double> small(g.carriers, 1e-3);
    std::array<phy::OfdmPowers, kOfdmRungs> powers{};
    powers.fill({ones, small, ones, small});
    return OfdmReducer::make(g, powers);
}

const OfdmReducer& wideReducer() {
    static const OfdmReducer reducer = [] {
        const std::optional<OfdmReducer> made = makeReducer(phy::kWideOfdm);
        if (!made) std::abort();  // the tables are the test's own
        return *made;
    }();
    return reducer;
}

OfdmController controllerFor(const OfdmControllerConfig& c) {
    const std::optional<OfdmController> made = OfdmController::make(wideReducer(), c);
    CHECK(made.has_value());
    if (!made) std::abort();
    return *made;
}

// A member on a flat channel at x dB per-carrier Es/N0: every rung's information per coded bit.
phy::MemberInformation flat(double x_db) {
    phy::MemberInformation member;
    for (std::size_t i = 0; i < kOfdmRungs; ++i) {
        const Rung* rung = rungOfCode(kOfdmRungCodes[i]);
        member.per_bit[i] = phy::InformationCurve(rung->modulation).at(std::pow(10.0, x_db / 10.0));
    }
    return member;
}

std::size_t indexOf(RungCode code) {
    for (std::size_t i = 0; i < kOfdmRungs; ++i)
        if (kOfdmRungCodes[i] == code) return i;
    return kOfdmRungs;
}

OfdmControllerConfig config(RungCode first, SurplusBound bound = {0.0, 0.0, 0.0, 0.0}) {
    OfdmControllerConfig c{.geometry = phy::kWideOfdm,
                           .first = first,
                           .full_rate = {},
                           .policy = {.horizon_s = 60.0,
                                      .cost = {.up_s = 5.0, .down_s = 2.0, .retry_up_s = 5.0},
                                      .bound = bound}};
    // The robust rungs slower than any OFDM one: a drop across needs their odds, which a slot
    // without a carrier SNR never gives.
    for (const Rung& rung : kRungs)
        c.full_rate[ladderIndex(rung.code)] =
            rung.waveform == Waveform::Ofdm
                ? 100.0 * static_cast<double>(phy::constellationOf(rung.modulation).bits) *
                      rung.rate.value()
                : 10.0 * static_cast<double>(rung.code.value);
    return c;
}

// A burst of `members` slots at x dB, all accepted or none, settled at `rung`.
struct Burst {
    std::vector<OfdmSlot> slots;
    OfdmBurstView view;
    Burst(RungCode rung, double x_db, bool accepted, std::size_t members = 13)
        : slots(members, OfdmSlot{.information = flat(x_db), .accepted = accepted}),
          view{.descriptor = rung, .read_rung = rung, .slots = slots, .announced = members} {}
};

constexpr RungCode kSix{6};

}  // namespace

ULTRA_TEST(theAnchorsAreTheThresholdTables) {
    for (std::size_t i = 0; i < kOfdmRungs; ++i) {
        const auto rung = kOfdmRungCodes[i].value;
        constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
        CHECK(kWideOfdmAnchors[i].fifty_db ==
              test::awgnThresholdDb(phy::kWideOfdm, rung, false).value_or(kNaN));
        CHECK(kNarrowOfdmAnchors[i].fifty_db ==
              test::awgnThresholdDb(phy::kNarrowOfdm, rung, false).value_or(kNaN));
        CHECK(kWideOfdmAnchors[i].ten_db > kWideOfdmAnchors[i].fifty_db);
        CHECK(kNarrowOfdmAnchors[i].ten_db > kNarrowOfdmAnchors[i].fifty_db);
    }
    CHECK(kWideOfdmAnchors.back().ten_db == 16.0003);  // rate.md's table, test's 16.000303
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
        const double expected = config(kSix).full_rate[ladderIndex(kOfdmRungCodes[i])] *
                                decodeProbability(kWideOfdmAnchors[i], 6.0);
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

ULTRA_TEST(aStrongEligibleBurstClimbsOneRungNeverTwo) {
    auto controller = controllerFor(config(kSix));
    const Burst strong(kSix, 25.0, true);
    CHECK(controller.burst(strong.view) == RungCode{7});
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
    const Burst strong(kSix, 25.0, true);  // p ~ 1 at 6 and 7
    CHECK(controller.burst(strong.view) == kNoRung);
    c.policy.cost.up_s *= 0.9 * r6 / ((r6 + r7) / 2.0);  // below the U_r break-even: it climbs
    auto cheaper = controllerFor(c);
    CHECK(cheaper.burst(strong.view) == RungCode{7});
}

ULTRA_TEST(withNothingToRepayAChangeTheControllerHolds) {
    auto c = config(kSix);
    c.policy.horizon_s = 0.0;  // every surplus is then minus its cost
    auto controller = controllerFor(c);
    const Burst strong(kSix, 25.0, true);
    CHECK(controller.burst(strong.view) == kNoRung);  // hold: no wish
    const Burst faded(kSix, 2.0, false);
    CHECK(controller.burst(faded.view) == kNoRung);
    c.policy.cost.up_s = kInf;
    CHECK(!OfdmController::make(wideReducer(), c).has_value());  // a cost is finite
}

ULTRA_TEST(aLostDescriptorNeverClimbsAndAddsNothing) {
    auto controller = controllerFor(config(kSix));
    Burst strong(kSix, 25.0, true);
    strong.view.descriptor = std::nullopt;
    CHECK(controller.burst(strong.view) == kNoRung);
    CHECK(std::isnan(controller.expected(kSix)));
    Burst unproven(RungCode{7}, 25.0, false);  // nothing accepted: nothing proven, nothing settles
    unproven.view.descriptor = std::nullopt;
    CHECK(controller.burst(unproven.view) == kNoRung);
    CHECK(controller.settled() == kSix);
}

// The reviewer's case (2026-12-15): a drop 7 -> 5 commanded and applied, then 5's descriptor lost
// with a member accepted at 5. Holding 7 would put 7 on the air from 5, two rungs with no evidence.
ULTRA_TEST(aLostDescriptorWithAnAcceptedMemberSettlesWhereItWasRead) {
    auto controller = controllerFor(config(RungCode{7}));
    const Burst faded(RungCode{7}, 2.0, false);
    CHECK(controller.burst(faded.view) == RungCode{5});
    Burst proven(RungCode{5}, 25.0, true);
    proven.view.descriptor = std::nullopt;
    CHECK(controller.burst(proven.view) == kNoRung);
    CHECK(controller.settled() == RungCode{5});
    // A sender's own step-down seen only through its members: the next climb is from 4, one rung.
    Burst lower(RungCode{4}, 25.0, true);
    lower.view.descriptor = std::nullopt;
    CHECK(controller.burst(lower.view) == kNoRung);
    CHECK(controller.settled() == RungCode{4});
    const Burst strong(RungCode{4}, 25.0, true);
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
    const Burst unaccepted(kSix, 25.0, false);
    CHECK(controller.burst(unaccepted.view) == kNoRung);
    Burst invalid(kSix, 25.0, true);
    for (OfdmSlot& slot : invalid.slots)
        slot.information = phy::MemberInformation{};  // NaN everywhere: no reading
    invalid.view.announced = 0;
    CHECK(controller.burst(invalid.view) == kNoRung);
    const Burst strong(kSix, 25.0, true);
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
    const std::size_t i = indexOf(kSix);
    const double p = decodeProbability(kWideOfdmAnchors[i], 25.0);
    CHECK(std::abs(controller.expected(kSix) -
                   config(kSix).full_rate[ladderIndex(kSix)] * p / 4.0) < 1e-9);
}

// Climb 6 -> 7, a lost descriptor with nothing accepted, 7 confirmed with nothing accepted, then a
// strong burst back at 6: the wish after it.
RungCode afterAFailedClimb(double retry_up_s) {
    auto c = config(kSix);
    c.policy.cost.retry_up_s = retry_up_s;
    auto controller = controllerFor(c);
    const Burst strong(kSix, 25.0, true);
    CHECK(controller.burst(strong.view) == RungCode{7});
    Burst lost(RungCode{7}, 0.0, false);
    lost.view.descriptor = std::nullopt;
    CHECK(controller.burst(lost.view) == kNoRung);
    CHECK(controller.settled() == kSix);        // nothing proven yet
    const Burst dead(RungCode{7}, 0.0, false);  // confirmed at 7, nothing accepted
    CHECK(controller.burst(dead.view) != RungCode{8});
    CHECK(controller.settled() == RungCode{7});
    const Burst back(kSix, 25.0, true);
    return controller.burst(back.view);
}

ULTRA_TEST(aFailedClimbRestartsTheWindowAndPaysTheRetryCost) {
    CHECK(afterAFailedClimb(1e6) == kNoRung);      // 7 again costs the retry: hold
    CHECK(afterAFailedClimb(5.0) == RungCode{7});  // at the ordinary cost it would climb
}

// Active again after the robust side (rate.md, The crossing and the connect pick): the entered rung
// is settled and nothing is weighed until the side's own bursts come.
ULTRA_TEST(enteringAgainSettlesTheRungWithAnEmptyWindow) {
    auto controller = controllerFor(config(kSix));
    const Burst strong(kSix, 25.0, true);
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
    const Burst strong(kSix, 25.0, true);
    CHECK(never.burst(strong.view) == kNoRung);  // an infinite bound forbids every climb
}

}  // namespace ultra::rate

namespace ultra::rate {

// Below rung 4 the OFDM side weighs the robust rungs from each member's carrier SNR (rate.md, The
// crossing and the connect pick): a burst nothing OFDM would carry, whose members' LTS reads spread
// R3/7 six widths over its x50 through the rung's shift, drops across to spread; DQPSK, which no
// OFDM reading reaches (the held-out check refused the pair), reads nothing. A member whose LTS the
// meter reads none (below its resolution) casts no vote across, so half the members without one
// leave spread's odds as they were; the burst with none at all, alone, never drops: no evidence is
// never a drop.
ULTRA_TEST(aDeadOfdmBurstDropsAcrossOnItsCarrierSnr) {
    const RungCode four = kOfdmRungCodes.front();
    const std::optional<CarrierScale> scale = carrierScale(four);
    const std::optional<RobustCurves> spread = robustCurves(RungCode{2});
    CHECK(scale && spread);
    if (!scale || !spread) return;
    const std::optional<double> shift = carrierShiftDb(*scale, kSpreadScale);
    CHECK(shift.has_value());
    if (!shift) return;
    const double carrier = spread->carrier_snr_db.x50 + 6.0 * spread->carrier_snr_db.width - *shift;
    auto controller = controllerFor(config(four));
    Burst dead(four, -20.0, false);
    for (OfdmSlot& slot : dead.slots)
        slot.carrier_snr_db = carrier;
    const RungCode wish = controller.burst(dead.view);
    CHECK(wish.value >= 1 && wish.value <= 2);
    CHECK_NEAR(controller.expected(RungCode{2}),
               config(four).full_rate[ladderIndex(RungCode{2})] *
                   spread->carrier_snr_db.at(carrier + *shift),
               1e-9);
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

// A burst whose members' LTS all read none adds no robust evidence of its own (Codex on #347): it
// counts 0 at the robust rungs in the window's mean, so alone it never drops, but after a burst
// with one robust vote the window still holds that vote, halved, and the wish stands. One reading
// among thirteen members carries the burst's robust odds; announced members rx never reported count
// 0: one read member of three announced reads a third.
ULTRA_TEST(aBurstWithoutAReadingAddsNoRobustEvidence) {
    const RungCode four = kOfdmRungCodes.front();
    const std::optional<CarrierScale> scale = carrierScale(four);
    const std::optional<RobustCurves> spread = robustCurves(RungCode{2});
    CHECK(scale && spread);
    if (!scale || !spread) return;
    const std::optional<double> shift = carrierShiftDb(*scale, kSpreadScale);
    CHECK(shift.has_value());
    if (!shift) return;
    const double carrier = spread->carrier_snr_db.x50 + 6.0 * spread->carrier_snr_db.width - *shift;
    const double one = config(four).full_rate[ladderIndex(RungCode{2})] *
                       spread->carrier_snr_db.at(carrier + *shift);
    auto controller = controllerFor(config(four));
    Burst voted(four, -20.0, false);
    voted.slots.front().carrier_snr_db = carrier;
    const RungCode wish = controller.burst(voted.view);
    CHECK(wish.value >= 1 && wish.value <= 2);
    CHECK_NEAR(controller.expected(RungCode{2}), one, 1e-9);
    const Burst blind(four, -20.0, false);
    CHECK(controller.burst(blind.view) == wish);
    CHECK_NEAR(controller.expected(RungCode{2}), one / 2.0, 1e-9);
    auto alone = controllerFor(config(four));
    CHECK(alone.burst(blind.view) == kNoRung);
    auto erased = controllerFor(config(four));
    Burst few(four, -20.0, false, 1);
    few.slots.front().carrier_snr_db = carrier;
    few.view.announced = 3;
    erased.burst(few.view);
    CHECK_NEAR(erased.expected(RungCode{2}), one / 3.0, 1e-9);
}

}  // namespace ultra::rate

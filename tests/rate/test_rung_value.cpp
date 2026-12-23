// What a rung is worth to the OFDM controller (docs/design/rate.md, Sends a frame takes).

#include <cmath>
#include <optional>

#include "check.hpp"
#include "ofdm_controller_fixture.hpp"
#include "rate/frame_sends.hpp"

namespace ultra::rate {

namespace {

RungCode wishOwing(std::optional<std::size_t> owed) {
    auto controller = controllerFor(config(kSix));
    Burst strong(kSix, 25.0, true);
    if (owed)
        strong.view.owed = OwedRuns{.hold = {*owed}, .unreported_frames = 0, .change = {*owed}};
    return controller.burst(strong.view);
}

RungCode wishHolding(double unreported) {
    auto controller = controllerFor(config(kSix));
    Burst burst(kSix, kSevenDb, true);
    burst.view.unreported_bytes = unreported;
    return controller.burst(burst.view);
}

constexpr double kNineInTenLostDb = 2.6;  // at rung 6, on a steady channel

RungCode wishAfter(bool accepted) {
    auto controller = controllerFor(config(kSix));
    return controller.burst(Burst(kSix, kNineInTenLostDb, accepted).view);
}

}  // namespace

// A rung whose first copies fail still earns its joined ones: at 8.1 dB rung 9 decodes few single
// copies and every pair, so it is worth about half its full rate, not a tenth.
ULTRA_TEST(aRungIsValuedByItsJoinedCopies) {
    auto controller = controllerFor(config(RungCode{8}));
    const Burst burst(RungCode{8}, 8.1, true);
    (void)controller.burst(burst.view);
    const double once = steadyShares(indexOf(RungCode{9}), 8.1, burst.view.slots.size()).once;
    CHECK(once < 0.1);
    const double alone = config(kSix).full_rate[ladderIndex(RungCode{9})] * once;
    CHECK(controller.expected(RungCode{9}) > 5.0 * alone);
    CHECK(controller.expected(RungCode{9}) <=
          config(kSix).full_rate[ladderIndex(RungCode{9})] / 1.9);
}

// Near the end of the file a change has no time to pay: the same burst climbs with the file's
// length unknown or long, and holds with a frame left.
ULTRA_TEST(theHorizonEndsWithTheFile) {
    CHECK(wishOwing(std::nullopt) == RungCode{13});
    CHECK(wishOwing(1'000'000) == RungCode{13});
    CHECK(wishOwing(static_cast<std::size_t>(config(kSix).frame_bytes[ladderIndex(kSix)])) ==
          kNoRung);
    CHECK(wishOwing(0) == kNoRung);
}

// The end is counted within H and no longer from 2 H on: far from it no byte changes the wish.
ULTRA_TEST(aFarEndIsNotCounted) {
    const auto frame = static_cast<std::size_t>(config(kSix).frame_bytes[ladderIndex(kSix)]);
    for (std::size_t frames = 130; frames < 143; ++frames)
        for (const std::size_t extra : {0U, 1U}) {
            auto controller = controllerFor(config(kSix));
            Burst burst(kSix, kSevenDb, true);
            const std::vector<std::size_t> owed{frames * frame + extra};
            burst.view.owed = OwedRuns{.hold = owed, .unreported_frames = 0, .change = owed};
            CHECK(controller.burst(burst.view) == RungCode{7});
        }
}

// Each unbroken run is cut into frames of its own: seven short holes take rung 6 or a faster one
// the same seven frames, so the faster one has no fewer to send and the change cannot pay.
ULTRA_TEST(shortHolesFillNoFasterFrames) {
    const auto frame = static_cast<std::size_t>(config(kSix).frame_bytes[ladderIndex(kSix)]);
    const auto wish_for = [&](const std::vector<std::size_t>& runs) {
        auto controller = controllerFor(config(kSix));
        Burst strong(kSix, 25.0, true);
        strong.view.owed = OwedRuns{.hold = runs, .unreported_frames = 0, .change = runs};
        return controller.burst(strong.view);
    };
    CHECK(wish_for(std::vector<std::size_t>(26, frame)) == kNoRung);
    CHECK(wish_for({26 * frame}) != kNoRung);
}

// One price for every known length: a byte more or less at the horizon's end changes no wish.
ULTRA_TEST(theHorizonsEndIsNoStep) {
    const auto at = static_cast<std::size_t>(60.0 * config(kSix).full_rate[ladderIndex(kSix)]);
    for (const std::size_t owed : {at - 1, at, at + 1})
        CHECK(wishOwing(owed) == wishOwing(at));
}

// A re-cut sends again what the receiver holds past the ACK's mask: more than the change gains, and
// it holds.
ULTRA_TEST(aChangePaysForTheFramesTheSenderCannotKnowOf) {
    CHECK(wishHolding(0.0) == RungCode{7});
    const LadderRate& full = config(kSix).full_rate;
    const double r7 = full[ladderIndex(RungCode{7})];
    const double gain = 60.0 * (r7 - full[ladderIndex(kSix)]) - 5.0 * r7;
    CHECK(wishHolding(gain - 10.0) == RungCode{7});
    CHECK(wishHolding(gain + 10.0) == kNoRung);
}

// A failed copy is half a decode: here rung 6 loses nine copies in ten and decodes every pair,
// so rung 5 is faster; but with a whole burst's copies held, the next burst completes them.
ULTRA_TEST(aChangePaysForTheCopiesItsRecutDrops) {
    CHECK_NEAR(steadyShares(indexOf(kSix), kNineInTenLostDb, 13).once, 0.1, 0.03);
    CHECK(wishAfter(true) == RungCode{5});
    CHECK(wishAfter(false) == kNoRung);
}

ULTRA_TEST(theSendsOfAFrameBoundItsCopies) {
    CHECK(frameSends(0.0, 0.0).mean == 1.0 && frameSends(0.0, 0.0).saved_by_copy == 0.0);
    // Independent sends: a copy held is worth nothing. Joining that always works: exactly two.
    CHECK_NEAR(frameSends(0.5, 0.25).mean, 2.0, 1e-12);
    CHECK_NEAR(frameSends(0.5, 0.25).saved_by_copy, 0.0, 1e-12);
    CHECK_NEAR(frameSends(1.0, 0.0).mean, 2.0, 1e-12);
    CHECK_NEAR(frameSends(1.0, 0.0).saved_by_copy, 1.0, 1e-12);
    CHECK(std::isinf(frameSends(1.0, 1.0).mean) && frameSends(1.0, 1.0).saved_by_copy == 0.0);
}

}  // namespace ultra::rate

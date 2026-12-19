// Which controller runs a call's receiver (rate.md, The crossing and the connect pick): the
// settled rung's side, and a crossing up judged once. It fails on a drop back across inside its
// trial, or when a robust burst settles with the command to cross still outstanding (retired);
// it holds once the OFDM side settles a full window with an accepted DATA member. Codex's cases
// on #328: a lost command, a refused re-cut, a lost descriptor with a valid member, a burst lost
// whole, a lost reverse ACK.

#include <cstddef>
#include <optional>

#include "base/rung.hpp"
#include "check.hpp"
#include "engine/controller_side.hpp"
#include "rate/ofdm_controller.hpp"

namespace ultra::engine {

namespace {

constexpr RungCode kRobust{3};
constexpr RungCode kOfdm{4};
constexpr RungCode kOfdmHigher{6};

SideChange entering(RungCode rung) {
    return {.enter = rung};
}
constexpr SideChange kFailedAndRetired{
    .crossing_failed = true, .retire_command = true, .enter = std::nullopt};

// A robust receiver at rung 3 whose last burst's wish commanded the crossing to rung 4.
ControllerSide commandedAcross() {
    ControllerSide side(kRobust);
    CHECK(side.settle(kRobust, true) == SideChange{});
    side.commanded(kOfdm);
    return side;
}

}  // namespace

// A call has no type: either side starts as its first rung says, and settling its own side's
// rungs hands nothing over.
ULTRA_TEST(theFirstRungPicksTheStartingSide) {
    ControllerSide robust(RungCode{1});
    CHECK(!robust.ofdm());
    CHECK(robust.settle(RungCode{2}, true) == SideChange{});
    CHECK(robust.settle(kRobust, true) == SideChange{});
    ControllerSide ofdm(kOfdmHigher);
    CHECK(ofdm.ofdm());
    for (std::size_t n = 0; n < 2 * rate::kOfdmWindowBursts; ++n)
        CHECK(ofdm.settle(n % 2 == 0 ? kOfdm : kOfdmHigher, true) == SideChange{});
}

// A crossing up whose OFDM side settles a full window, an accepted member among it, holds: once,
// at the window's last burst counting the entering one. A drop across after it is a drop.
ULTRA_TEST(aCrossingUpHeldForAWindowIsHeldOnce) {
    ControllerSide side = commandedAcross();
    CHECK(side.settle(kOfdm, true) == entering(kOfdm));
    CHECK(side.ofdm());
    for (std::size_t n = 2; n < rate::kOfdmWindowBursts; ++n)
        CHECK(side.settle(kOfdmHigher, false) == SideChange{});
    CHECK(side.settle(kOfdmHigher, false) ==
          (SideChange{.crossing_held = true, .enter = std::nullopt}));
    CHECK(side.settle(kOfdm, true) == SideChange{});
    CHECK(side.settle(kRobust, true) == entering(kRobust));
    CHECK(!side.ofdm());
}

// A window of OFDM bursts that settled (descriptors decoded) with no member accepted clears
// nothing: the trial runs on, held at the first burst with one, failed by a drop back before it.
ULTRA_TEST(aWindowWithNoAcceptedMemberHoldsNothing) {
    ControllerSide side = commandedAcross();
    CHECK(side.settle(kOfdm, false) == entering(kOfdm));
    for (std::size_t n = 1; n < 2 * rate::kOfdmWindowBursts; ++n)
        CHECK(side.settle(kOfdm, false) == SideChange{});
    CHECK(side.settle(kOfdm, true) == (SideChange{.crossing_held = true, .enter = std::nullopt}));
    ControllerSide dropped = commandedAcross();
    CHECK(dropped.settle(kOfdm, false) == entering(kOfdm));
    for (std::size_t n = 1; n < 2 * rate::kOfdmWindowBursts; ++n)
        CHECK(dropped.settle(kOfdm, false) == SideChange{});
    CHECK(dropped.settle(kRobust, true) == (SideChange{.crossing_failed = true, .enter = kRobust}));
}

// A lost command, or a refused re-cut: the sender never left rung 3, so a robust burst settles
// with the crossing still commanded. Failed once, the command retired; the next try is rate's,
// after its wait, and is on trial afresh.
ULTRA_TEST(aCrossingCommandedButNeverMadeFailsOnce) {
    ControllerSide side = commandedAcross();
    CHECK(side.settle(kRobust, true) == kFailedAndRetired);
    side.commanded(kNoRung);
    CHECK(side.settle(kRobust, true) == SideChange{});
    side.commanded(kOfdm);
    CHECK(side.settle(kRobust, false) == kFailedAndRetired);
}

// A burst lost whole at rung 4 (nothing settles it): probation steps the sender back to 3, whose
// burst settles with the command outstanding. A failed crossing, as the lost command.
ULTRA_TEST(aCrossingBurstLostWholeFailsAtTheReturn) {
    ControllerSide side = commandedAcross();
    side.commanded(kOfdm);  // the lost burst's own wish: the command still outstanding
    CHECK(side.settle(kRobust, true) == kFailedAndRetired);
}

// Only the flipped chirp arrived. Link now asks for the old rung, but nothing settled and
// there was no ACK. The first proof of the sender's rung decides the pending crossing.
ULTRA_TEST(aChirpAloneCannotCancelThePendingCrossing) {
    ControllerSide side = commandedAcross();
    side.commanded(kRobust);
    CHECK(!side.ofdm());
    CHECK(side.settle(kRobust, true) == kFailedAndRetired);
    side.commanded(kNoRung);
    CHECK(side.settle(kRobust, true) == SideChange{});
}

ULTRA_TEST(aCrossingProvenAfterAChirpAloneStartsItsWindowAtTheProof) {
    ControllerSide side = commandedAcross();
    side.commanded(kRobust);
    CHECK(!side.ofdm());
    CHECK(side.settle(kOfdm, true) == entering(kOfdm));
    side.commanded(kNoRung);
    for (std::size_t n = 2; n < rate::kOfdmWindowBursts; ++n)
        CHECK(side.settle(kOfdm, true) == SideChange{});
    CHECK(side.settle(kOfdm, true) == (SideChange{.crossing_held = true, .enter = std::nullopt}));
    CHECK(side.settle(kRobust, true) == entering(kRobust));
}

// A lost descriptor with a valid member: the member proves rung 4, so the call enters the OFDM
// side; nothing failed.
ULTRA_TEST(aCrossingProvenByAMemberAloneEnters) {
    ControllerSide side = commandedAcross();
    CHECK(side.settle(kOfdm, true) == entering(kOfdm));
    side.commanded(kNoRung);
    CHECK(side.settle(kOfdm, true) == SideChange{});
}

// A lost reverse ACK: the crossing arrived (rung 4 settled), but its answer never reached the
// sender, whose probation steps it back to 3. A drop back inside the trial: failed.
ULTRA_TEST(aCrossingWhoseAnswerIsLostFailsOnTheDropBack) {
    ControllerSide side = commandedAcross();
    CHECK(side.settle(kOfdm, true) == entering(kOfdm));
    CHECK(side.settle(kRobust, true) == (SideChange{.crossing_failed = true, .enter = kRobust}));
}

// Commands that are not a crossing up are no attempt: a robust step, a crossing down, or one on
// the OFDM side.
ULTRA_TEST(onlyACrossingUpCommandedOnTheRobustSideIsAnAttempt) {
    ControllerSide robust(kRobust);
    robust.commanded(RungCode{2});
    CHECK(robust.settle(kRobust, true) == SideChange{});
    ControllerSide ofdm(kOfdmHigher);
    ofdm.commanded(kOfdm);
    CHECK(ofdm.settle(kOfdmHigher, true) == SideChange{});
    ofdm.commanded(kRobust);
    CHECK(ofdm.settle(kOfdmHigher, true) == SideChange{});
    CHECK(ofdm.settle(kRobust, true) == entering(kRobust));  // an OFDM-born call's drop
}

}  // namespace ultra::engine

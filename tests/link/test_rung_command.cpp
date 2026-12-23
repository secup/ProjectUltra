// RungCommander alone: what each burst's mark and evidence do to the receiver's rung and command
// (docs/design/link.md, Rung changes). The sender's side is in test_turns.cpp.

#include <array>
#include <optional>
#include <utility>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "link/link_fixture.hpp"
#include "link/rung_command.hpp"

using namespace ultra;

using namespace link_fixture;

ULTRA_TEST(oneMisreadMarkNeverStrandsTheOldRung) {
    // While a command is outstanding both marks are legal. A flipped mark with nothing decoded is
    // answered from the end its mark names; a down step is adopted only provisionally. A misread's
    // retries at the old mark flip it back: answered at the old rung, the command restored and
    // repeated.
    link::RungCommander commander(kRung2, lengthOf);
    commander.want(kRung1);
    CHECK(commander.burst(0, true, kNothing) == lengthOf(kRung1));  // the misread
    CHECK(commander.current() == kRung1 && commander.provisional());
    CHECK(commander.ackRung() == kNoRung);
    for (int retry = 0; retry < 3; ++retry)
        CHECK(commander.burst(0, false, kRung2) == lengthOf(kRung2));
    CHECK(commander.current() == kRung2 && commander.ackRung() == kRung1);
    CHECK(!commander.provisional());
    // The change really applied, its first burst's members all lost: adopted provisionally.
    CHECK(commander.burst(0, true, kNothing) == lengthOf(kRung1));
    // Then a member decodes at rung 1: DATA-proven.
    CHECK(commander.burst(0, true, kRung1) == lengthOf(kRung1));
    CHECK(commander.current() == kRung1 && commander.ackRung() == kNoRung);
    CHECK(!commander.provisional());
}

ULTRA_TEST(aProvisionalDownStepTakesNoCommandUntilConfirmed) {
    // The mark's parity tells two rungs apart: until a second burst confirms the adopted rung,
    // a third rung's command would leave a flip back ambiguous, so rate's wish is dropped.
    link::RungCommander commander(kRung3, lengthOf);
    commander.want(kRung2);
    CHECK(commander.burst(0, true, kNothing) == lengthOf(kRung2));
    commander.want(kRung1);
    CHECK(commander.ackRung() == kNoRung);  // not yet: a flip back must still name 3
    CHECK(commander.burst(0, false, kNothing) == lengthOf(kRung3));  // a misread after all
    CHECK(commander.current() == kRung3 && commander.ackRung() == kRung2);
    // Applied for real this time, and confirmed by the next burst at its mark (no decode needed).
    CHECK(commander.burst(0, true, kNothing) == lengthOf(kRung2));
    CHECK(commander.burst(0, true, kNothing) == lengthOf(kRung2));
    CHECK(commander.current() == kRung2 && !commander.provisional());
    commander.want(kRung1);
    CHECK(commander.ackRung() == kRung1);
}

ULTRA_TEST(twoMisreadsNeverLoseTheSender) {
    // The command is lost, so the sender stays at 2 with mark 0; two misread marks adopt and
    // confirm rung 1. The rung left stays what the other mark names: the sender's next correct
    // burst is answered at its own end, and its first decoded member brings the commander back.
    link::RungCommander commander(kRung2, lengthOf);
    commander.want(kRung1);
    CHECK(commander.burst(0, true, kNothing) == lengthOf(kRung1));
    CHECK(commander.burst(0, true, kNothing) == lengthOf(kRung1));
    CHECK(commander.current() == kRung1 && !commander.provisional());
    CHECK(commander.rungFor(false) == kRung2);
    CHECK(commander.burst(0, false, kNothing) == lengthOf(kRung2));  // answered, at 2's end
    CHECK(commander.burst(0, false, kRung2) == lengthOf(kRung2));    // decoded: back at 2
    CHECK(commander.current() == kRung2 && !commander.mark());
    commander.want(kRung1);
    CHECK(commander.ackRung() == kRung1);
}

ULTRA_TEST(aDecodedMemberOutranksTheMark) {
    // The shape a DATA member decoded at is the sender's rung, whatever the mark said: even a
    // receiver wrong on both marks (here at 3, the sender at 1 two changes on, the same parity)
    // follows the first decoded member.
    link::RungCommander commander(kRung3, lengthOf);
    commander.want(kRung2);
    CHECK(commander.burst(0, true, kRung2) == lengthOf(kRung2));
    commander.want(kRung1);
    CHECK(commander.burst(0, false, kRung1) == lengthOf(kRung1));
    CHECK(commander.current() == kRung1 && commander.ackRung() == kNoRung);
    link::RungCommander lost(kRung3, lengthOf);
    CHECK(lost.burst(0, false, kRung1) == lengthOf(kRung1));  // same mark, another rung
    CHECK(lost.current() == kRung1 && !lost.mark());
}

ULTRA_TEST(theReceiversEndIsTheSendersOnAStep) {
    // Both ways, the receiver keys from the rung the mark names: the sender's own burst end,
    // whether the sender applied the command or missed it.
    for (const auto& [from, to] :
         {std::pair{kRung2, kRung1}, std::pair{kRung1, kRung2}, std::pair{kRung3, kRung2}}) {
        link::RungCommander commander(from, lengthOf);
        commander.want(to);
        CHECK(commander.burst(7000, false, kNothing) == 7000 + lengthOf(from));  // missed it
        link::RungCommander applied(from, lengthOf);
        applied.want(to);
        CHECK(applied.burst(7000, true, to) == 7000 + lengthOf(to));
    }
}

ULTRA_TEST(anUpStepTheChannelCannotCarryIsCommandedBack) {
    // The sender applied the up step and nothing decodes there. The receiver takes the mark's word
    // for the switch and commands the rung left back, a new mark flip.
    link::RungCommander commander(kRung1, lengthOf);
    commander.want(kRung2);
    CHECK(commander.burst(0, true, kNothing) == lengthOf(kRung2));
    CHECK(commander.current() == kRung2 && commander.mark() && commander.ackRung() == kRung1);
    commander.want(kRung3);  // never a third rung while one is outstanding
    CHECK(commander.ackRung() == kRung1);
    CHECK(commander.burst(0, true, kNothing) == lengthOf(kRung2));  // the command back, unheard
    CHECK(commander.ackRung() == kRung1);
    CHECK(commander.burst(0, false, kRung1) == lengthOf(kRung1));  // the sender came back
    CHECK(commander.current() == kRung1 && !commander.mark() && commander.ackRung() == kNoRung);
}

// The command back answers a burst that brought nothing. A member decoded at the rung later, its
// two copies joined, withdraws it: the ACK it earns must not send the sender away. A command rate
// gave for the rung below stands.
constexpr std::array kUpSteps{std::pair{kRung1, kRung2}, std::pair{kRung2, kRung3},
                              std::pair{kRung3, RungCode{4}}};
ULTRA_TEST(aRungThatCarriesAfterAllWithdrawsItsCommandBack) {
    for (const auto& [from, to] : kUpSteps) {
        link::RungCommander commander(from, lengthOf);
        commander.want(to);
        commander.burst(0, true, kNothing);
        CHECK(commander.ackRung() == from);
        CHECK(commander.burst(0, true, to) == lengthOf(to));
        CHECK(commander.current() == to && commander.ackRung() == kNoRung);
        commander.want(from);
        commander.burst(0, true, to);
        CHECK(commander.ackRung() == from);
    }
}

// A misread mark in between adopts the way back provisionally, and the decode ends that too. A
// second misread restores the command first; the decode withdraws it all the same.
ULTRA_TEST(misreadsNeverKeepACommandBackFromARungThatCarries) {
    for (const auto& [from, to] : kUpSteps) {
        for (const int misreads : {1, 2}) {
            link::RungCommander commander(from, lengthOf);
            commander.want(to);
            commander.burst(0, true, kNothing);
            for (int n = 0; n < misreads; ++n)
                commander.burst(0, n % 2 != 0, kNothing);
            CHECK(commander.provisional() == (misreads == 1));
            commander.burst(0, true, to);
            CHECK(commander.current() == to && commander.ackRung() == kNoRung);
        }
    }
}

ULTRA_TEST(aFailedReturnFromAnUpStepIsADownStep) {
    // The command back reaches the sender, and its first burst back fails too. That is a down step
    // nothing carried: provisional, then confirmed by the next burst.
    link::RungCommander commander(kRung1, lengthOf);
    commander.want(kRung2);
    commander.burst(0, true, kNothing);  // the up step, failed: commanded back to 1
    CHECK(commander.burst(0, false, kNothing) == lengthOf(kRung1));
    CHECK(commander.current() == kRung1 && commander.provisional());
    CHECK(commander.burst(0, false, kNothing) == lengthOf(kRung1));
    CHECK(commander.current() == kRung1 && !commander.provisional());
    CHECK(commander.ackRung() == kNoRung && commander.rungFor(true) == kRung2);
}

ULTRA_TEST(aMisreadUpStepHeals) {
    // A sender that never heard the up step keeps rung 1 and mark 0; one misread mark makes the
    // receiver take it for the switch and command rung 1 back. The sender's next burst (mark 0)
    // is then that command applied, and settles where both already are.
    link::RungCommander commander(kRung1, lengthOf);
    commander.want(kRung2);
    commander.burst(0, true, kNothing);  // the misread
    CHECK(commander.burst(0, false, kRung1) == lengthOf(kRung1));
    CHECK(commander.current() == kRung1 && !commander.mark() && commander.ackRung() == kNoRung);
}

ULTRA_TEST(aFlippedMarkNamingNothingIsNotAnswered) {
    // At a call's start nothing is on the other mark: a flip with nothing decoded is a misread
    // or a stranger, and goes unanswered. A decoded member of this call is followed.
    link::RungCommander commander(kRung2, lengthOf);
    CHECK(commander.rungFor(true) == std::nullopt);
    CHECK(!commander.burst(0, true, kNothing).has_value());
    CHECK(commander.burst(0, false, kNothing) == lengthOf(kRung2));
    CHECK(commander.burst(0, true, kRung1) == lengthOf(kRung1));
    CHECK(commander.current() == kRung1 && commander.rungFor(false) == kRung2);
}

ULTRA_TEST(aDecodedMemberTakesTheMarkItWasReadWith) {
    // The decoded shape names the rung, the mark as read its parity. A misread there inverts the
    // receiver's parity (the sender's step-down after two unheard windows ends what follows,
    // test_step_down.cpp); the next correctly read decode re-aligns it. A predicted parity would
    // keep the inversion for good.
    link::RungCommander commander(kRung1, lengthOf);
    CHECK(commander.burst(0, true, kRung1) == lengthOf(kRung1));  // the sender's 0, read as 1
    CHECK(commander.current() == kRung1 && commander.mark());
    CHECK(commander.burst(0, false, kRung1) == lengthOf(kRung1));  // read right: re-aligned
    CHECK(commander.current() == kRung1 && !commander.mark());
    commander.want(kRung2);
    CHECK(commander.burst(0, false, kNothing) == lengthOf(kRung1));
    CHECK(commander.ackRung() == kRung2);
}

ULTRA_TEST(aSenderLeftBehindIsAdoptedAndThenCommanded) {
    // The sender missed 2 -> 1 and two misreads left the receiver at 1. The sender's bursts at 2
    // flip the mark with no command out: the receiver adopts 2 on the mark's word, provisionally,
    // as it does a down step. Then rate's wish for 1 is a command to a sender really at 2, not the
    // receiver's own rung (which went out as no command at all).
    link::RungCommander commander(kRung2, lengthOf);
    commander.want(kRung1);
    commander.burst(0, true, kNothing);
    commander.burst(0, true, kNothing);
    CHECK(commander.current() == kRung1 && !commander.provisional());
    CHECK(commander.burst(0, false, kNothing) == lengthOf(kRung2));
    CHECK(commander.current() == kRung2 && commander.provisional());
    commander.want(kRung1);  // one burst to confirm first
    CHECK(commander.ackRung() == kNoRung);
    CHECK(commander.burst(0, false, kNothing) == lengthOf(kRung2));
    commander.want(kRung1);
    CHECK(commander.ackRung() == kRung1);
}

ULTRA_TEST(anAdoptionFlippedBackRestoresNoCommand) {
    // A misread that flips a free receiver onto the rung it left is healed by the sender's next
    // burst: the old rung is current again, and nothing is commanded that rate did not ask for.
    link::RungCommander commander(kRung1, lengthOf);
    commander.want(kRung2);
    commander.burst(0, true, kRung2);  // the step, decoded: 2 current, 1 left
    CHECK(commander.burst(0, false, kNothing) == lengthOf(kRung1));  // a misread: 1 adopted
    CHECK(commander.burst(0, true, kNothing) == lengthOf(kRung2));   // flipped back
    CHECK(commander.current() == kRung2 && commander.ackRung() == kNoRung);
    CHECK(!commander.provisional());
}

ULTRA_TEST(anInvertedParityOnOneRungDoesNotHoldTheSender) {
    // A decode at 2 under a misread mark leaves 2 current and 2 left, mark 1; the sender is at 2,
    // mark 0. Then 2 stops carrying. Its correctly read bursts flip the mark: 2 is adopted at mark
    // 0 (one rung either way, so its end was never in doubt), and rate's 1 goes out once the next
    // burst confirms it.
    link::RungCommander commander(kRung2, lengthOf);
    CHECK(commander.burst(0, true, kRung2) == lengthOf(kRung2));
    CHECK(commander.burst(0, false, kNothing) == lengthOf(kRung2));
    commander.want(kRung1);
    CHECK(commander.burst(0, false, kNothing) == lengthOf(kRung2));
    commander.want(kRung1);
    CHECK(commander.ackRung() == kRung1 && !commander.mark());
}

ULTRA_TEST(aRestoredRungCarriesNoStaleCommand) {
    // A commanded down step (its restore the command), confirmed; a flip with no command adopts 3
    // (its restore none); a flip back, decoded at 2 or not, ends at 2/1 with no command and 3 on
    // the other mark: the command the first step restored never comes back.
    for (const std::optional<RungCode> back : {std::optional{kRung2}, kNothing}) {
        link::RungCommander commander(kRung3, lengthOf);
        commander.want(kRung2);
        commander.burst(0, true, kNothing);
        commander.burst(0, true, kNothing);  // confirmed
        CHECK(commander.burst(0, false, kNothing) == lengthOf(kRung3));
        CHECK(commander.current() == kRung3 && commander.provisional());
        CHECK(commander.burst(0, true, back) == lengthOf(kRung2));
        CHECK(commander.current() == kRung2 && commander.mark() && !commander.provisional());
        CHECK(commander.ackRung() == kNoRung && commander.rungFor(false) == kRung3);
    }
}

ULTRA_TEST(aDecodeElsewhereDropsAProvisionalStepsCommand) {
    // A provisional 3 -> 2 and then a flipped decode at 1: the sender is at 1, and the step's
    // command (2) is not restored.
    link::RungCommander commander(kRung3, lengthOf);
    commander.want(kRung2);
    commander.burst(0, true, kNothing);
    CHECK(commander.burst(0, false, kRung1) == lengthOf(kRung1));
    CHECK(commander.current() == kRung1 && !commander.mark() && commander.ackRung() == kNoRung);
}

ULTRA_TEST(aSenderThatMovedRetiresTheCommandItMissed) {
    // Between OFDM rungs the mark stays (link.md, Rung changes): the decoded rung itself shows the
    // sender moved. A command it missed is repeated while it stays (5, 6 commanded), and retired
    // once it steps down on its own (4): never 6 over 4, two rungs above the rung it sends.
    const link::BurstLength length = [](RungCode rung) { return SampleTime{1000} * rung.value; };
    const RungCode five{5};
    const RungCode four{4};
    const RungCode six{6};
    link::RungCommander commander(five, length);
    commander.want(six);
    CHECK(commander.burst(0, false, five) == length(five));  // the command missed
    CHECK(commander.ackRung() == six);                       // repeated
    CHECK(commander.burst(0, false, four) == length(four));  // the sender's own step-down
    CHECK(commander.current() == four && commander.ackRung() == kNoRung);
    commander.want(five);  // rate's next wish, from where the sender is
    CHECK(commander.ackRung() == five);
}

ULTRA_TEST(aRetiredCommandIsSaidAgainOnlyWhenWishedAgain) {
    // An OFDM burst decodes at the old rung with the command missed: retired, the ACK carries no
    // rung until rate wishes it again from this burst's evidence.
    const link::BurstLength length = [](RungCode rung) { return SampleTime{1000} * rung.value; };
    const RungCode five{5};
    const RungCode six{6};
    link::RungCommander commander(five, length);
    commander.want(six);
    CHECK(commander.burst(0, false, five) == length(five));
    commander.retire();
    CHECK(commander.ackRung() == kNoRung && commander.current() == five);
    commander.want(six);
    CHECK(commander.ackRung() == six);
}

ULTRA_TEST(noRungIsNoEvidence) {
    link::RungCommander commander(kRung2, lengthOf);
    CHECK(commander.burst(0, false, kNoRung) == lengthOf(kRung2));
    CHECK(commander.current() == kRung2);
}

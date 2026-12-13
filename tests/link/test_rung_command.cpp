// RungCommander alone: what each burst's mark and evidence do to the receiver's rung and command
// (docs/design/link.md, Rung changes). The sender's side is in test_turns.cpp.

#include <utility>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "link/rung_command.hpp"

using namespace ultra;

namespace {

constexpr SampleTime kSlot = 245760;  // one member (a 5.12 s frame)
constexpr SampleTime kChirp = 57600;  // the burst's chirp

constexpr RungCode kRung1{1};
constexpr RungCode kRung2{2};
constexpr RungCode kRung3{3};

// A burst's air length: its chirp, its slots (one 10.24 s rung 1 slot, or three 5.12 s slots)
// and peak control's 1024-sample tail.
SampleTime lengthOf(RungCode rung) {
    return rung == kRung1 ? kChirp + 2 * kSlot + 1024 : kChirp + 3 * kSlot + 1024;
}

}  // namespace

ULTRA_TEST(oneMisreadMarkNeverStrandsTheOldRung) {
    // Codex on #123: while a command is outstanding both marks are legal. A flipped mark with
    // nothing decoded is answered from the end its mark names; a down step is adopted only until
    // the next burst says otherwise. A misread's retries at the old mark flip it back: answered at
    // the old rung, the command restored and repeated.
    link::RungCommander commander(kRung2, lengthOf);
    commander.want(kRung1);
    CHECK(commander.burst(0, true, false) == lengthOf(kRung1));  // the misread
    CHECK(commander.current() == kRung1 && commander.ackRung() == kNoRung);
    for (int retry = 0; retry < 3; ++retry)
        CHECK(commander.burst(0, false, true) == lengthOf(kRung2));
    CHECK(commander.current() == kRung2 && commander.ackRung() == kRung1);
    // The change really applied, its first burst's members all lost: the end it names, adopted.
    CHECK(commander.burst(0, true, false) == lengthOf(kRung1));
    // Then a member decodes at rung 1: settled.
    CHECK(commander.burst(0, true, true) == lengthOf(kRung1));
    CHECK(commander.current() == kRung1 && commander.ackRung() == kNoRung);
}

ULTRA_TEST(anAdoptedDownStepTakesNoCommandUntilConfirmed) {
    // The mark's parity tells two rungs apart: until a second burst confirms the adopted rung,
    // a third rung's command would leave a flip back ambiguous, so rate's wish waits.
    link::RungCommander commander(kRung3, lengthOf);
    commander.want(kRung2);
    CHECK(commander.burst(0, true, false) == lengthOf(kRung2));
    commander.want(kRung1);
    CHECK(commander.ackRung() == kNoRung);  // not yet: a flip back must still name 3
    CHECK(commander.burst(0, false, false) == lengthOf(kRung3));  // a misread after all
    CHECK(commander.current() == kRung3 && commander.ackRung() == kRung2);
}

ULTRA_TEST(theReceiversEndIsTheSendersOnAStep) {
    // Both ways, the receiver keys from the rung the mark names: the sender's own burst end,
    // whether the sender applied the command or missed it.
    for (const auto& [from, to] : {std::pair{kRung2, kRung1}, std::pair{kRung1, kRung2}}) {
        link::RungCommander commander(from, lengthOf);
        commander.want(to);
        CHECK(commander.burst(7000, false, false) == 7000 + lengthOf(from));  // missed it
        link::RungCommander applied(from, lengthOf);
        applied.want(to);
        CHECK(applied.burst(7000, true, true) == 7000 + lengthOf(to));
    }
}

ULTRA_TEST(anUpStepTheChannelCannotCarryIsCommandedBack) {
    // Mac on #123: the sender applied the up step and nothing decodes there. The receiver takes
    // the mark's word for the switch and commands the settled rung back, a new mark flip.
    link::RungCommander commander(kRung1, lengthOf);
    commander.want(kRung2);
    CHECK(commander.burst(0, true, false) == lengthOf(kRung2));
    CHECK(commander.current() == kRung2 && commander.mark() && commander.ackRung() == kRung1);
    commander.want(kRung3);  // never a third rung while one is outstanding
    CHECK(commander.ackRung() == kRung1);
    CHECK(commander.burst(0, true, false) == lengthOf(kRung2));  // the command back, unheard
    CHECK(commander.ackRung() == kRung1);
    CHECK(commander.burst(0, false, true) == lengthOf(kRung1));  // the sender came back
    CHECK(commander.current() == kRung1 && !commander.mark() && commander.ackRung() == kNoRung);
}

ULTRA_TEST(aMisreadUpStepHeals) {
    // A sender that never heard the up step keeps rung 1 and mark 0; one misread mark makes the
    // receiver take it for the switch and command rung 1 back. The sender's next burst (mark 0)
    // is then that command applied, and settles where both already are.
    link::RungCommander commander(kRung1, lengthOf);
    commander.want(kRung2);
    commander.burst(0, true, false);  // the misread
    CHECK(commander.burst(0, false, true) == lengthOf(kRung1));
    CHECK(commander.current() == kRung1 && !commander.mark() && commander.ackRung() == kNoRung);
}

ULTRA_TEST(anUnexpectedMarkIsNotAnswered) {
    link::RungCommander commander(kRung2, lengthOf);
    CHECK(!commander.burst(0, true, false).has_value());  // no command outstanding
    CHECK(!commander.burst(0, true, true).has_value());
    CHECK(commander.burst(0, false, false) == lengthOf(kRung2));
}

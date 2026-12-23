// An OFDM sender with nothing heard walks down on its own (docs/design/link.md, Timeouts and
// failure): one rung, then across to rung 3, inside the three changes the epoch bound allows
// without a confirmation.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "link/link_fixture.hpp"
#include "link/turns.hpp"

using namespace ultra;
using namespace link_fixture;
using link::ArqReceiver;
using link::ArqSender;

namespace {

// Two unheard windows at `rung`: the first resends there, the second moves the sender.
void twoMissesAt(link::SenderTurns& turns, RungCode rung) {
    for (int n = 0; n < link::kUnheardTurnsToStepDown; ++n) {
        const std::optional<link::BurstPlan> plan = unheardTurn(turns);
        CHECK(plan && plan->rung == rung);
    }
}

// A heard word that commands `rung`, naming `epoch`.
void commanded(link::SenderTurns& turns, RungCode rung, std::uint8_t epoch) {
    CHECK(turns.next(0).has_value());
    turns.sent(lengthOf(turns.rung()));
    wire::AckWord word = ArqReceiver{}.ack(rung, wire::DriveAdvice::Hold);
    word.move_epoch = epoch;
    CHECK(turns.acked(word, 0) && turns.rung() == rung);
}

}  // namespace

// An OFDM sender steps down on its own too: two unheard windows move it one rung down, its
// unacknowledged bytes re-cut at the new rung's capacity in a new epoch; its mark stays between
// OFDM rungs (the descriptor names the rung). Two more take it across to rung 3 whatever lies
// between, flipping the mark, and on down to rung 1, the floor.
ULTRA_TEST(anOfdmSenderStepsDownByRecutting) {
    ArqSender arq(13);
    queueFile(arq, kOfdmRungCodes.back());
    link::SenderTurns turns(arq, kA, {kOfdmRungCodes.back(), &capacityOf}, fixedWindow(13), 0);
    twoMissesAt(turns, kOfdmRungCodes.back());
    const RungCode below = kOfdmRungCodes[kOfdmRungCodes.size() - 2];
    CHECK(arq.epoch() == 1 && arq.origin() == 13);
    std::optional<link::BurstPlan> plan = unheardTurn(turns);
    CHECK(plan && plan->rung == below && !plan->mark && plan->seqs.size() == 13);
    if (plan)
        for (const std::uint16_t seq : plan->seqs)
            CHECK(arq.piece(seq).bytes.size() == capacityOf(below));
    (void)unheardTurn(turns);
    plan = unheardTurn(turns);  // the crossing down: a robust rung's block, the mark flipped
    CHECK(plan && plan->rung == kRung3 && plan->mark);
    CHECK(arq.epoch() == 2);
    if (plan)
        for (const std::uint16_t seq : plan->seqs)
            CHECK(arq.piece(seq).bytes.size() == capacityOf(kRung3));
    (void)unheardTurn(turns);
    twoMissesAt(turns, kRung2);
    for (int n = 0; n < 4; ++n) {  // the floor
        plan = unheardTurn(turns);
        CHECK(plan && plan->rung == kRung1);
    }
}

// A usable word between the two steps starts the walk again: one rung at a time.
ULTRA_TEST(aHeardWordRestartsTheWalkDown) {
    ArqSender arq(13);
    queueFile(arq, RungCode{8});
    link::SenderTurns turns(arq, kA, {RungCode{8}, &capacityOf}, fixedWindow(13), 0);
    twoMissesAt(turns, RungCode{8});
    CHECK(turns.next(0).has_value());
    turns.sent(lengthOf(turns.rung()));
    CHECK(turns.acked(ArqReceiver{}.ack(kNoRung, wire::DriveAdvice::Hold), 0));
    twoMissesAt(turns, RungCode{7});
    CHECK(turns.rung() == RungCode{6});
}

// Commanded changes no word has confirmed leave fewer of the three the epoch bound allows. The walk
// still arrives at rung 3: with one spent by its second step, with two by its first.
ULTRA_TEST(aWalkDownArrivesWithUnconfirmedCommandsBehindIt) {
    for (const int commands : {1, 2}) {
        ArqSender arq(13);
        queueFile(arq, RungCode{8});
        link::SenderTurns turns(arq, kA, {RungCode{8}, &capacityOf}, fixedWindow(13), 0);
        for (int n = 0; n < commands; ++n)
            commanded(turns, n == 0 ? RungCode{10} : RungCode{9}, 0);
        twoMissesAt(turns, turns.rung());
        if (commands == 1) {
            CHECK(turns.rung() == RungCode{9});
            twoMissesAt(turns, RungCode{9});
        }
        CHECK(turns.rung() == kRung3 && arq.openEpochs() == link::kMaxOpenEpochs);
    }
}

// With four epochs open no re-cut is accepted, here after three commands no word confirmed. Each
// word's command is refused; the one that spends the sends is followed by the sender's own step,
// refused too, and that is the move on record.
ULTRA_TEST(aRefusedCommandGivesWayToTheSpentSendsStep) {
    ArqSender arq(13);
    ArqReceiver rx;
    queueFile(arq, RungCode{8});
    link::SenderTurns turns(arq, kA, {RungCode{8}, &capacityOf}, fixedWindow(13), 0);
    for (const RungCode rung : {RungCode{7}, RungCode{6}, RungCode{5}})
        commanded(turns, rung, 0);
    CHECK(arq.openEpochs() == link::kMaxOpenEpochs);
    for (int n = 1; n <= kMaxSends; ++n) {
        CHECK(turns.next(0).has_value());
        turns.sent(lengthOf(turns.rung()));
        CHECK(turns.acked(rx.ack(RungCode{8}, wire::DriveAdvice::Hold), 0));
        const std::optional<link::RungMove> move = turns.takeMove();
        const bool spent = n == kMaxSends;
        CHECK(move && !move->accepted && move->rung == RungCode{5});
        CHECK(move && move->requested == RungCode{static_cast<std::uint8_t>(spent ? 4 : 8)});
        CHECK(move &&
              move->cause == (spent ? link::MoveCause::SendsSpent : link::MoveCause::Command));
    }
    CHECK(!turns.next(0) && arq.failed());
}

// At 500 Hz there is no rung 3: an unheard sender at rung 4 goes to rung 2, its mark flipped, then
// to rung 1, and stays.
ULTRA_TEST(aNarrowSenderCrossesDownToRungTwo) {
    ArqSender arq(2);
    queueFile(arq, RungCode{4});
    link::SenderRungs rungs{RungCode{4}, &capacityOf};
    rungs.band = Band::Narrow;
    link::SenderTurns turns(arq, kA, std::move(rungs), fixedWindow(2), 0);
    twoMissesAt(turns, RungCode{4});
    CHECK(turns.rung() == kRung2 && turns.mark());
    twoMissesAt(turns, kRung2);
    CHECK(turns.rung() == kRung1 && !turns.mark());
    twoMissesAt(turns, kRung1);
    CHECK(turns.rung() == kRung1);
}

// A word commanding rung 3 at 500 Hz is no answer: no size is asked of that rung, its mask acks
// nothing, its chirp and anchor flags are not taken, and the turn counts as unheard. A word without
// a command, and one across to OFDM, are obeyed. The same word moves a wideband sender.
ULTRA_TEST(aNarrowSenderRefusesTheRungItsBandLacks) {
    constexpr RungCode kDqpsk{3};
    std::vector<RungCode> asked;
    ArqSender arq(2);
    queueFile(arq, kRung2);
    link::SenderRungs rungs{kRung2, [&asked](RungCode rung) {
                                asked.push_back(rung);
                                return capacityOf(rung);
                            }};
    rungs.band = Band::Narrow;
    link::SenderTurns turns(
        arq, kA, std::move(rungs),
        [&asked](RungCode rung) {
            asked.push_back(rung);
            return std::size_t{2};
        },
        0);
    const auto answer = [](link::SenderTurns& sender, wire::AckWord word) {
        CHECK(sender.next(0).has_value());
        sender.sent(lengthOf(sender.rung()));
        return sender.acked(word, 0);
    };
    wire::AckWord word = ArqReceiver{}.ack(kDqpsk, wire::DriveAdvice::Hold);
    word.next_short = true;
    word.anchor_optional = true;
    CHECK(!answer(turns, word) && turns.lastFate() == link::AckFate::Unusable);
    CHECK(turns.rung() == kRung2 && arq.epoch() == 0 && !turns.takeMove());
    CHECK(std::ranges::find(asked, kDqpsk) == asked.end());
    const std::optional<link::BurstPlan> again = turns.next(0);
    CHECK(again && !again->short_chirp && !again->anchor_optional);
    turns.sent(lengthOf(kRung2));
    word.next_short = word.anchor_optional = false;
    word.rung = kNoRung;
    CHECK(turns.acked(word, 0) && turns.rung() == kRung2);
    word.rung = RungCode{4};
    CHECK(answer(turns, word) && turns.rung() == RungCode{4});

    ArqSender wide_arq(2);
    queueFile(wide_arq, kRung2);
    link::SenderTurns wide(wide_arq, kA, {kRung2, &capacityOf}, fixedWindow(2), 0);
    word.rung = kDqpsk;
    CHECK(answer(wide, word) && wide.rung() == kDqpsk);
}

// The refused word acknowledges nothing, whatever it carries: group 1 would retire seq 0 and mask 2
// says seq 1 arrived. The same words without the command do both.
ULTRA_TEST(aRefusedCommandsMaskCountsForNothing) {
    struct Claim {
        std::uint8_t group;
        std::uint16_t mask;
    };
    for (const Claim claim : {Claim{1, 0}, Claim{0, 2}}) {
        for (const RungCode command : {RungCode{3}, kNoRung}) {
            ArqSender arq(2);
            queueFile(arq, kRung2);
            link::SenderRungs rungs{kRung2, &capacityOf};
            rungs.band = Band::Narrow;
            link::SenderTurns turns(arq, kA, std::move(rungs), fixedWindow(2), 0);
            CHECK(turns.next(0).has_value() && arq.owes(0) && arq.owes(1));
            turns.sent(lengthOf(kRung2));
            wire::AckWord word = ArqReceiver{}.ack(command, wire::DriveAdvice::Hold);
            word.group = claim.group;
            word.frame_mask = claim.mask;
            const bool refused = command != kNoRung;
            CHECK(turns.acked(word, 0) != refused);
            CHECK(arq.base() == (refused ? 0 : claim.group));
            CHECK(arq.owes(0) == (refused || claim.group == 0));
            CHECK(arq.owes(1) == (refused || claim.mask == 0));
            if (refused) CHECK(arq.newlyReleased().empty() && arq.newlyAcked().empty());
        }
    }
}

// The same from higher up: one rung down, then straight across to the band's fastest robust rung.
ULTRA_TEST(aNarrowSenderUnheardTwiceCrossesToRungTwo) {
    ArqSender arq(2);
    queueFile(arq, RungCode{8});
    link::SenderRungs rungs{RungCode{8}, &capacityOf};
    rungs.band = Band::Narrow;
    link::SenderTurns turns(arq, kA, std::move(rungs), fixedWindow(2), 0);
    twoMissesAt(turns, RungCode{8});
    twoMissesAt(turns, RungCode{7});
    CHECK(turns.rung() == kRung2 && turns.mark());
}

// An up-crossing is on probation (docs/design/link.md, The crossing): the first burst at the new
// waveform, unanswered twice, steps the sender back to the rung it left, however far below; the
// first usable word there ends it; nothing else is on probation.

#include <cstdint>
#include <optional>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "link/arq.hpp"
#include "link/link_fixture.hpp"
#include "link/turns.hpp"
#include "wire/ack_word.hpp"

using namespace ultra;
using namespace link_fixture;
using link::ArqReceiver;
using link::ArqSender;

namespace {

// A robust sender at rung 3 whose first burst's ACK, every member received, commands `command`.
ArqSender& queuedAtRung3(ArqSender& arq) {
    queueFile(arq, kRung3);
    return arq;
}
struct Crossed {
    ArqSender arq{13};
    ArqReceiver rx;
    link::SenderTurns turns{queuedAtRung3(arq), kA, link::SenderRungs{kRung3, &capacityOf},
                            fixedWindow(13), 0};
};
void commandFromRung3(Crossed& c, RungCode command) {
    const std::optional<link::BurstPlan> plan = c.turns.next(0);
    CHECK(plan && plan->rung == kRung3 && !plan->mark);
    if (!plan) return;
    for (const std::uint16_t seq : plan->seqs)
        c.rx.receive(seq, c.arq.piece(seq));
    c.turns.sent(plan->not_before + lengthOf(kRung3));
    CHECK(c.turns.acked(c.rx.ack(command, wire::DriveAdvice::Hold), 2000000));
}

// The next burst, every member received in the sender's newest epoch (adopted as a descriptor
// would announce it), answered with `command`.
void answerNext(Crossed& c, RungCode command, SampleTime at) {
    const std::optional<link::BurstPlan> plan = c.turns.next(0);
    CHECK(plan.has_value());
    if (!plan) return;
    (void)c.rx.adopt(c.arq.epoch(), c.arq.origin(), 16);
    for (const std::uint16_t seq : plan->seqs)
        (void)c.rx.receiveIn(c.arq.epoch(), seq, c.arq.piece(seq));
    c.turns.sent(plan->not_before + lengthOf(plan->rung));
    CHECK(c.turns.acked(c.rx.ack(command, wire::DriveAdvice::Hold), at));
}

}  // namespace

// An up-crossing is on probation (link.md, The crossing): the first burst at the new waveform,
// unanswered, goes again (its copies join); unanswered twice, the sender steps back to the rung it
// left, re-cut at its block, its mark flipped back.
ULTRA_TEST(anUnansweredUpCrossingStepsBackAfterTwoWindows) {
    Crossed c;
    commandFromRung3(c, RungCode{4});
    CHECK(c.arq.epoch() == 1);  // the crossing re-cut at rung 4's block
    std::optional<link::BurstPlan> plan = unheardTurn(c.turns);
    CHECK(plan && plan->rung == RungCode{4} && plan->mark);
    CHECK(c.arq.epoch() == 1);  // the same frames again: their copies join
    plan = unheardTurn(c.turns);
    CHECK(plan && plan->rung == RungCode{4} && plan->mark);
    CHECK(c.arq.epoch() == 2);  // two unanswered windows stepped back, re-cut again
    plan = unheardTurn(c.turns);
    CHECK(plan && plan->rung == kRung3 && !plan->mark);
    CHECK(c.arq.epoch() == 2);
    if (plan)
        for (const std::uint16_t seq : plan->seqs)
            CHECK(c.arq.piece(seq).bytes.size() == capacityOf(kRung3));
    plan = unheardTurn(c.turns);  // back at rung 3, the ordinary rule: two windows
    CHECK(plan && plan->rung == kRung3);
}

// Probation ends at the first usable word at the new waveform: after it the crossing holds as any
// rung does, two unheard windows to step down.
ULTRA_TEST(aCrossingAnsweredOnceIsOffProbation) {
    Crossed c;
    commandFromRung3(c, RungCode{4});
    CHECK(c.turns.rung() == RungCode{4});
    answerNext(c, kNoRung, 4000000);
    std::optional<link::BurstPlan> plan = unheardTurn(c.turns);
    CHECK(plan && plan->rung == RungCode{4});
    plan = unheardTurn(c.turns);
    CHECK(plan && plan->rung == RungCode{4});
    plan = unheardTurn(c.turns);
    CHECK(plan && plan->rung == kRung3);
}

// A command that does not cross up (a robust step, or a crossing down) carries no probation.
ULTRA_TEST(onlyAnUpCrossingIsOnProbation) {
    for (const RungCode command : {kRung2, RungCode{4}}) {
        Crossed c;
        commandFromRung3(c, command);
        if (command == RungCode{4}) {
            // Answered at 4 (off probation), commanded down across to 3.
            answerNext(c, kRung3, 4000000);
        }
        const RungCode at = command == kRung2 ? kRung2 : kRung3;
        std::optional<link::BurstPlan> plan = unheardTurn(c.turns);
        CHECK(plan && plan->rung == at);
        plan = unheardTurn(c.turns);
        CHECK(plan && plan->rung == at);
    }
    CHECK(link::crossesUp(kRung3, RungCode{4}) && link::crossesUp(kRung1, RungCode{13}));
    CHECK(!link::crossesUp(RungCode{4}, kRung3) && !link::crossesUp(kRung2, kRung3) &&
          !link::crossesUp(RungCode{4}, RungCode{5}));
}

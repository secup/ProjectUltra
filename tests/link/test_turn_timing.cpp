#include "base/sample_time.hpp"
#include "check.hpp"
#include "link/turn_timing.hpp"

using namespace ultra;

ULTRA_TEST(aReplyKeysAfterTheDeafAfterAndTheGuard) {
    // A burst read as ending at 1,000,000 from a station deaf 0.11 s after its frames.
    CHECK(link::replyNotBefore(1000000, 5280) == 1000000 + 5280 + 480);
}

ULTRA_TEST(aReplyLandsInTheWaitersWindowWhateverTheReadingsError) {
    // The replier reads the end up to the guard off, either way, and starts anywhere within its
    // envelope: every such start lies in the waiter's window, and none while it is deaf.
    const SampleTime end = 2000000;
    const SampleTime deaf = 9600;
    const link::ReplyWindow window = link::replyWindow(end, deaf);
    for (const SampleTime error : {-wire::kReplyGuard, SampleTime{0}, wire::kReplyGuard}) {
        const SampleTime not_before = link::replyNotBefore(end + error, deaf);
        for (const SampleTime late : {SampleTime{0}, wire::kMaxAnswerLateness}) {
            CHECK(not_before + late >= window.earliest);
            CHECK(not_before + late <= window.latest);
        }
    }
    CHECK(window.earliest == end + deaf);
}

ULTRA_TEST(aRepliersSlackBoundsTheWindowsEnd) {
    // A replier that starts within `slack` of its not_before, whatever the reading's error, lands
    // by the window's end at that slack, and the window ends no later: session's waits (a call's
    // own slack) and link's (the protocol's envelope) are one rule.
    const SampleTime end = 2000000;
    const SampleTime deaf = 9600;
    for (const SampleTime slack : {SampleTime{0}, SampleTime{4800}, wire::kMaxAnswerLateness}) {
        const link::ReplyWindow window = link::replyWindow(end, deaf, slack);
        CHECK(link::replyNotBefore(end + wire::kReplyGuard, deaf) + slack == window.latest);
        CHECK(window.earliest == end + deaf);
    }
    CHECK(link::replyWindow(end, deaf).latest ==
          link::replyWindow(end, deaf, wire::kMaxAnswerLateness).latest);
}

ULTRA_TEST(aLateAnswerFreesItsSenderAfterItsDeafAfter) {
    // An answer the waiter could not read may have started at the window's latest: its sender
    // hears again its deaf-after and the guard past that answer's end, and no earlier answer
    // ends later.
    const link::ReplyWindow window = link::replyWindow(2000000, 9600);
    const SampleTime answer = 8000;
    const SampleTime deaf = 5280;
    const SampleTime free = link::afterLatestAnswer(window, answer, deaf);
    CHECK(free == window.latest + answer + deaf + wire::kReplyGuard);
    CHECK(link::replyNotBefore(window.earliest + answer, deaf) < free);
}

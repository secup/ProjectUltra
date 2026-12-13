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

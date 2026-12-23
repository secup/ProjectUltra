// A crossed call whose own Connect is reported after the peer's is decoded (call_harness.hpp).

#include <optional>

#include "base/sample_time.hpp"
#include "call_harness.hpp"
#include "check.hpp"
#include "session/call_control.hpp"
#include "tx/tx_job.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::session {

using namespace harness;

// The lower takes the higher's call while its own Connect is on the air: the answer follows that
// Connect inside the wait of the higher, whichever comes first, the report or the decode.
ULTRA_TEST(theLowerAnswersInTimeThoughItsConnectIsReportedLate) {
    for (const bool reported_late : {false, true})
        for (const SampleTime slack : {kReplySlack, kMaxAnswerLateness}) {
            CallSettings calling = settingsFor("W1AW", 3);
            calling.attempts = 1;
            calling.reply_slack = slack;
            CallSettings answering = settingsFor("VE2ABC", 4);
            answering.reply_slack = slack;
            Station higher{CallControl(calling), wire::hashCallsign(calling.me)};
            Station lower{CallControl(answering), wire::hashCallsign(answering.me)};
            CHECK(higher.control.call(callsignOf("VE2ABC")));
            const OnAir from_higher = higher.transmit(0, lower.hash).value_or(OnAir{});
            CHECK(lower.control.call(callsignOf("W1AW")));
            const std::optional<tx::TxJob> ours = lower.control.takeJob();
            CHECK(ours.has_value());
            if (!ours) return;
            const OnAir on_air =
                airOf(*ours, from_higher.end + 7200,
                      wire::callPairKey(lower.hash, higher.hash, lower.control.keys().callee));
            const Sent report{on_air.end, on_air.end + kDeafAfter};
            if (!reported_late) lower.control.sent(report);
            lower.control.heard(heardOf(from_higher));
            if (reported_late) lower.control.sent(report);
            CHECK(lower.control.state() == CallState::Answered);
            higher.control.heard(heardOf(on_air));
            const OnAir ack = lower.transmit(on_air.end, higher.hash).value_or(OnAir{});
            CHECK(ack.decoded && ack.start <= on_air.end + kReplyGuard + slack);
            higher.control.advance(ack.start);
            higher.control.heard(heardOf(ack));
            CHECK(higher.control.state() == CallState::Connected);
            CHECK(lower.control.state() == CallState::Connected);
        }
}

}  // namespace ultra::session

// The call's air timing: how long its frames last and when a heard or missed peer hears again
// (link/turn_timing.hpp's rules at the session's frames).

#include <algorithm>

#include "link/turn_timing.hpp"
#include "session/call_control.hpp"
#include "tx/control_tx.hpp"

namespace ultra::session {

SampleTime CallControl::longFrameSamples(Band band) {
    constexpr Modulation kModulation = tx::kControlModulation;
    return tx::robustFrameSamples(band, kModulation,
                                  tx::controlCode(kModulation, wire::kLongContentBytes).air_bits);
}

SampleTime CallControl::peerFreeAfter(SampleTime heard_end) const {
    return link::replyNotBefore(heard_end, peer_deaf_after_);
}

SampleTime CallControl::missedAnswerOver(SampleTime deadline) const {
    return link::replyNotBefore(deadline + longFrameSamples(settings_.band), kMaxDeafAfter);
}

SampleTime CallControl::replyLatest(const Sent& sent, SampleTime announced) const {
    const SampleTime end = std::max(sent.frame_end, sent.planned_end);
    const SampleTime deaf_after = std::max(sent.hears_again - end, announced);
    return link::replyWindow(end, deaf_after, settings_.reply_slack).latest;
}

// A callee that answered but missed frame 3 waits out that frame, then identifies. Allow the
// same bounded keying delay as a reply. Only a caller leaving the short attempt waits for this.
SampleTime CallControl::calleeIdentOver(SampleTime answer_end, SampleTime deaf_after) const {
    const auto third = link::replyWindow(answer_end, deaf_after, settings_.reply_slack);
    const auto closing =
        link::replyWindow(missedAnswerOver(third.latest), 0, settings_.reply_slack);
    return link::afterLatestAnswer(closing, longFrameSamples(settings_.band), deaf_after);
}

void CallControl::leaveReplyTurn() {
    if (deadline_) holdJobsUntil(missedAnswerOver(*deadline_));
    holdJobsUntil(callee_ident_until_);
}

SampleTime CallControl::exchangeSamples() const {
    return 2 * longFrameSamples(settings_.band) + 2 * announced_ + 2 * kReplyGuard +
           settings_.reply_slack + link::kRoundTrip;
}

}  // namespace ultra::session

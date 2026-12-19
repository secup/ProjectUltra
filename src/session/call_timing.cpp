// The call's air timing: how long its frames last and when a heard or missed peer hears again
// (link/turn_timing.hpp's rules at the session's frames).

#include <algorithm>
#include <variant>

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

// A crossed caller may still owe a different short callee time to identify.
// The radio can need all the reply slack after not_before. Do not queue an
// answer that would spend some of it waiting for the old turn to end.
bool CallControl::canAnswerCrossed(const Heard& heard) const {
    const auto deaf = std::get<wire::Connect>(heard.frame.body).deaf_after_ms;
    const auto due = link::replyNotBefore(heard.start + heard.samples, samplesFromMs(deaf));
    if (air_free_at_ > due || callee_ident_until_ > due) return false;
    if (short_ != ShortStep::None && deadline_ && missedAnswerOver(*deadline_) > due) return false;
    // An outstanding short report can put that limit later still, even after a redial.
    return std::ranges::none_of(taken_, [](const Taken& job) {
        return !job.answered &&
               (job.kind == ControlJob::CallSignature || job.kind == ControlJob::AnswerSignature ||
                job.kind == ControlJob::ShortConnect);
    });
}

SampleTime CallControl::exchangeSamples() const {
    return 2 * longFrameSamples(settings_.band) + 2 * announced_ + 2 * kReplyGuard +
           settings_.reply_slack + link::kRoundTrip;
}

}  // namespace ultra::session

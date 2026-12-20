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

void CallControl::waitForCrossedAnswer(const Heard& heard) {
    if (short_ != ShortStep::None) {
        leaveReplyTurn();
        const auto bytes = stream_bytes_;
        endExchange();  // revoke queued short jobs and retire their playout reports
        stream_bytes_ = bytes;
        drawSeq();
    }
    notePeer(heard, std::get<wire::Connect>(heard.frame.body).deaf_after_ms);
    retry_at_.reset();
    // An untaken Connect never reached the air: it gives its attempt back.
    const std::size_t untaken = std::erase_if(jobs_, [this](const Queued& q) {
        return q.kind == ControlJob::Connect && q.exchange == exchange_;
    });
    attempt_ -= static_cast<int>(untaken);
    // The lower hash answers right after its own Connect if it heard ours; one it started later
    // than an answer could never heard ours. Ours goes again once it hears again, if attempts
    // allow; else wait for its answer from the end of the Connect heard, with no retry before.
    // Ours taken but not yet reported is on the air, after the heard one began (the peer may be
    // answering it): its report sets the deadline from its end, and none may run out before.
    if (onAir(ControlJob::Connect)) {
        deadline_.reset();
        return;
    }
    const bool withheld = me_.value < peer_.value;
    const SampleTime heard_end = heard.start + heard.samples;
    const SampleTime envelope = kReplyGuard + settings_.reply_slack + link::kRoundTrip;
    const bool could_have_heard =
        !withheld && connect_end_ && heard.start <= *connect_end_ + envelope;
    deadline_ = heard_end + kReplyGuard + settings_.reply_slack;
    if (could_have_heard || attempt_ >= settings_.attempts) return;
    deadline_.reset();
    if (!withheld) {
        sendConnect(peer_free_at_);
        return;
    }
    withholdCrossedAnswer(heard_end, envelope);
}

// A lower hash is here only when it could not answer (canAnswerCrossed), and the higher never
// answers a crossed call. A Connect keyed past the higher's could-have-heard envelope (any path
// delay only moves it later) is a new call to it, but only if the higher hears all of it before its
// own retry may key: no earlier than missedAnswerOver of its answer deadline. Too late for that
// (this station's turn is held longer), it would cross the retry on the air; so it stays silent
// and answers the retry, its turn free by then. If none comes by the last back-off slot's frame
// (the higher out of attempts), its own deadline runs out and it retries as any caller does.
void CallControl::withholdCrossedAnswer(SampleTime heard_end, SampleTime envelope) {
    const SampleTime start = std::max(
        {peer_free_at_, heard_end + envelope + kReplyGuard, air_free_at_, callee_ident_until_});
    const SampleTime frame = longFrameSamples(settings_.band);
    const SampleTime peer_deadline =
        link::replyWindow(heard_end, peer_deaf_after_, settings_.reply_slack).latest;
    const SampleTime peer_retry = missedAnswerOver(peer_deadline);
    if (start + frame + link::kRoundTrip + kReplyGuard <= peer_retry) {
        sendConnect(start);
        return;
    }
    const auto last_slot = static_cast<SampleTime>(kBackoffSlots - 1);
    deadline_ = peer_retry + last_slot * exchangeSamples(peer_deaf_after_) + frame + kReplyGuard +
                settings_.reply_slack;
}

SampleTime CallControl::exchangeSamples(SampleTime deaf_after) const {
    return 2 * longFrameSamples(settings_.band) + 2 * deaf_after + 2 * kReplyGuard +
           settings_.reply_slack + link::kRoundTrip;
}

}  // namespace ultra::session

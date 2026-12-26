// The call's air timing: how long its frames last and when a heard or missed peer hears again
// (link/turn_timing.hpp's rules at the session's frames).

#include <algorithm>
#include <variant>

#include "link/turn_timing.hpp"
#include "session/call_control.hpp"
#include "sync/chirp.hpp"
#include "tx/control_tx.hpp"
#include "tx/signature_tx.hpp"
#include "wire/signature.hpp"

namespace ultra::session {

SampleTime CallControl::longFrameSamples(Band band) {
    constexpr Modulation kModulation = tx::kControlModulation;
    return tx::robustFrameSamples(band, kModulation,
                                  tx::controlCode(kModulation, wire::kLongContentBytes).air_bits);
}

SampleTime CallControl::wordFrameSamples(Band band) {
    constexpr Modulation kModulation = tx::kControlModulation;
    return tx::robustFrameSamples(band, kModulation,
                                  tx::controlCode(kModulation, wire::kShortContentBytes).air_bits);
}

SampleTime CallControl::shortFrameSamples(Band band) {
    SampleTime longest = 0;
    for (const tx::ShortCallCode& code : tx::kShortCallCodes)
        longest = std::max(
            longest, tx::robustFrameSamples(band, tx::kControlModulation, code.spec.air_bits));
    return longest;
}

SampleTime CallControl::peerFreeAfter(SampleTime heard_end) const {
    return link::replyNotBefore(heard_end, peer_deaf_after_);
}

SampleTime CallControl::missedAnswerOver(Band band, SampleTime deadline) const {
    return link::replyNotBefore(deadline + longFrameSamples(band), kMaxDeafAfter);
}

SampleTime CallControl::replyLatest(const Sent& sent, SampleTime announced) const {
    const SampleTime end = std::max(sent.frame_end, sent.planned_end);
    const SampleTime deaf_after = std::max(sent.hears_again - end, announced);
    return link::replyWindow(end, deaf_after, settings_.reply_slack).latest;
}

// How much longer than frame 3's latest start a callee listens: the full Connect that follows a
// failed short attempt (shortTimeOut) starts within it. After a lost frame 3 or 4 its caller waits
// out frame 4, after an answer signature it never heard only that signature, both as late as the
// protocol allows; the caller then bounds the unheard callee's deaf-after by the wire's longest.
SampleTime CallControl::connectPatience(Band band, SampleTime caller_deaf,
                                        SampleTime callee_deaf) const {
    const SampleTime frame = shortFrameSamples(band);
    const auto fourth = link::replyWindow(frame, caller_deaf, settings_.reply_slack);
    const SampleTime keyed = settings_.reply_slack + link::kRoundTrip;
    return keyed + std::max(link::afterLatestAnswer(fourth, frame, callee_deaf),
                            link::replyNotBefore(0, kMaxDeafAfter - callee_deaf));
}

// A callee that answered but missed frame 3 waits for its caller's full Connect, then identifies.
// Allow the same bounded keying delay as a reply. Only a caller that keys again after a failed
// short attempt waits for this, and its first full Connect does not: the callee listens for it.
// `cap` is the first burst the answer offered: that callee may listen longer still.
SampleTime CallControl::calleeIdentOver(Band band, SampleTime answer_end, SampleTime deaf_after,
                                        std::optional<RungCode> cap) const {
    const auto third = link::replyWindow(answer_end, deaf_after, settings_.reply_slack);
    const SampleTime listens =
        third.latest + firstBurstPatience(band, cap) +
        connectPatience(band, samplesFromMs(wire::deafAfterClassMs(deafClass())), deaf_after);
    const auto closing =
        link::replyWindow(missedAnswerOver(band, listens), 0, settings_.reply_slack);
    return link::afterLatestAnswer(closing, longFrameSamples(band), deaf_after);
}

// From the Grant's end, as its sender counts.
SampleTime CallControl::closingIdentBy(Band band, SampleTime heard, SampleTime waited) const {
    return heard + wordFrameSamples(band) + waited + settings_.reply_slack;
}

SampleTime CallControl::closingIdentRoom(SampleTime waited) const {
    return link::replyNotBefore(settings_.reply_slack + longFrameSamples(band_) + link::kRoundTrip +
                                    link::clockStretch(waited),
                                peer_deaf_after_);
}

void CallControl::leaveReplyTurn() {
    if (deadline_) holdJobsUntil(missedAnswerOver(band_, *deadline_));
    holdJobsUntil(callee_ident_until_);
}

// Not before its chirp was whole. From there on even a few symbols may do: a callee knows most bits
// of a signature to it.
bool mayHaveBeenRead(const TakenJob& taken, const Sent& sent) {
    if (sent.whole) return true;
    SampleTime frame = 0;
    if (taken.kind == ControlJob::CallSignature)
        frame = tx::signatureSamples(taken.band, wire::SignatureKind::Call);
    else if (taken.kind == ControlJob::AnswerSignature)
        frame = tx::signatureSamples(taken.band, wire::SignatureKind::Answer);
    else if (taken.kind == ControlJob::Connect)
        frame = CallControl::longFrameSamples(taken.band);
    else
        return true;
    const SampleTime chirp =
        2 * sync::sweepSpacingSamples(sync::chirpOf(taken.band, sync::ChirpLength::Full));
    return frame - (sent.planned_end - sent.frame_end) > chirp;
}

bool CallControl::airFreeBy(SampleTime due, bool names_me) const {
    const bool committed = std::ranges::any_of(jobs_, [names_me](const QueuedJob& q) {
        return q.teardown && (!names_me || q.kind != ControlJob::Ident);
    });
    const bool on_air = std::ranges::any_of(taken_, [this](const TakenJob& job) {
        return job.exchange != exchange_ || state_ == CallState::Idle;
    });
    return !committed && !on_air && airFreeAt() <= due;
}

// A crossed caller may still owe a different short callee time to identify.
// The radio can need all the reply slack after not_before. Do not queue an
// answer that would spend some of it waiting for the old turn to end.
bool CallControl::canAnswerCrossed(const Heard& heard) const {
    const auto deaf = std::get<wire::Connect>(heard.frame.body).deaf_after_ms;
    const auto due = link::replyNotBefore(heard.start + heard.samples, samplesFromMs(deaf));
    if (!airFreeBy(due, true) || callee_ident_until_ > due) return false;
    if (short_ != ShortStep::None && deadline_ && missedAnswerOver(band_, *deadline_) > due)
        return false;
    // An outstanding short report can put that limit later still, even after a redial.
    return std::ranges::none_of(taken_, [](const TakenJob& job) {
        return !job.answered &&
               (job.kind == ControlJob::CallSignature || job.kind == ControlJob::AnswerSignature ||
                job.kind == ControlJob::ShortConnect);
    });
}

bool CallControl::callUnsent() const {
    return attempt_ + short_attempt_ == 1 && std::ranges::any_of(jobs_, [this](const QueuedJob& q) {
               return q.exchange == exchange_;
           });
}

void CallControl::waitForCrossedAnswer(const Heard& heard) {
    if (short_ != ShortStep::None) {
        leaveReplyTurn();
        // What a first burst carried may have arrived: it goes in no call of another seq, and the
        // engine reports it. A setup it has not taken sent nothing.
        const std::size_t bytes = by_burst_ && !setup_ ? 0 : stream_bytes_;
        endExchange();  // revoke queued short jobs and retire their playout reports
        stream_bytes_ = bytes;
        drawSeq();
    }
    notePeer(heard, std::get<wire::Connect>(heard.frame.body).deaf_after_ms);
    retry_at_.reset();
    // An untaken Connect never reached the air: it gives its attempt back.
    const std::size_t untaken = std::erase_if(jobs_, [this](const QueuedJob& q) {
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
        {peer_free_at_, heard_end + envelope + kReplyGuard, airFreeAt(), callee_ident_until_});
    const SampleTime frame = longFrameSamples(band_);
    const SampleTime peer_deadline =
        link::replyWindow(heard_end, peer_deaf_after_, settings_.reply_slack).latest;
    const SampleTime peer_retry = missedAnswerOver(band_, peer_deadline);
    if (start + frame + link::kRoundTrip + kReplyGuard <= peer_retry) {
        sendConnect(start);
        return;
    }
    const auto last_slot = static_cast<SampleTime>(kBackoffSlots - 1);
    deadline_ = peer_retry + last_slot * exchangeSamples(band_, peer_deaf_after_) + frame +
                kReplyGuard + settings_.reply_slack;
}

SampleTime CallControl::exchangeSamples(Band band, SampleTime deaf_after) const {
    return 2 * longFrameSamples(band) + 2 * deaf_after + 2 * kReplyGuard + settings_.reply_slack +
           link::kRoundTrip;
}

NextConnect CallControl::nextConnect(Band b, SampleTime heard_end, SampleTime deaf,
                                     SampleTime held) const {
    const SampleTime deadline = link::replyWindow(heard_end, deaf, settings_.reply_slack).latest;
    const SampleTime first = missedAnswerOver(b, deadline);
    const auto last_slot = static_cast<SampleTime>(kBackoffSlots - 1);
    return {first,
            std::max(first, held) + last_slot * exchangeSamples(b, deaf) + settings_.reply_slack};
}

}  // namespace ultra::session

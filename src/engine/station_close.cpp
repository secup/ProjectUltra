// A hang-up where only the peer may start (docs/design/link.md, Close, Hanging up). A receiver is
// heard only in its ACK turn: it answers the call's bursts with Close instead of keying a
// Disconnect into the sender's retry. A sender in the peer's grant is heard only in that span. The
// Disconnect waits in session, held, and a redial waits behind it.

#include <algorithm>
#include <variant>

#include "engine/closed_burst.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_impl.hpp"
#include "link/turn_timing.hpp"
#include "rx/frame_lag.hpp"
#include "session/turn_keeper.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::engine {

namespace {

// No silence proves the sender stopped: a fade can hide any number of retries, and a lost first
// burst looks like a caller with nothing to send. So a closing call never keys its held Disconnect:
// it ends locally once the sender surely gave up. That bound is fixed at the hang-up (an unrelated
// chirp on the expected mark is a DATA event too, and renewing on events kept a station closing for
// ever). The sender's link-lost timer runs from what it last heard of us; once we close, all we
// send is Close, and a Close it hears ends its transfer, so only an answer from before the hang-up
// can have restarted it. Such an answer starts within a burst of the hang-up (one already committed
// keys after the burst it answers); the timer then runs 180 s, and the last burst the sender began
// before giving up ends within the longest key-down after it, decided within one more. Wall time:
// each key-down counts its lead as well as its burst (kMaxKeyDownSpanSamples).
constexpr SampleTime kClosingLifetime = kLinkLostSamples + 3 * kMaxKeyDownSpanSamples;

}  // namespace

// The operator sees the call end now. A sender that got a grant keys no more bursts: its last one's
// answer, or the peer's next Grant, frees its Disconnect, and link loss ends the wait. The data
// receiver stays under the call's generation, seq and
// key, and every answer it plans (already planned ones too) is a Close. Silence is judged on
// decided progress only (closingHolds): the input cursor is no proof of it while rx still holds a
// burst open (a retry after a fade).
void StationCore::Impl::enterClosing() {
    closing = true;
    closing_seq = calls->callSeq();
    closing_peer = calls->peerCallsign();
    closing_turns = calls->turns();
    closing_ask = calls->awaitedAsk();
    if (data_rx) {
        closing_timing = data_rx->timing();
        // The hang-up's step on this station's clock is that instant on the air: no capture
        // latency.
        closing_until = step_from + kClosingLifetime;
        data_rx->closeCall();
        for (AckJob& ack : acks_due)
            closeAck(ack);
    } else {
        closing_timing = data_tx->timing();
        closing_until = last_evidence + kLinkLostSamples;
        if (outcome_due) reportFailure(step_from, TransferEnd::HungUp);
    }
    // Heard again since its Empty, the peer has named itself ahead of a Grant.
    closing_between_polls = closing_turns.state() == session::TurnState::Waiting &&
                            (!keyed.empty() || calls->lastPeerStart() < empty_end);
    calls->hangUp({.ending = session::CallClose::Ending::Receiving});
    // A granter's keys once the span is over, or as soon as the peer gives the turn back.
    if (closing_turns.state() != session::TurnState::Granting) calls->retimeDisconnect(kHeldJob);
}

// By when a frame the peer starts as late as it may, `from` on, has shown its chirp.
SampleTime StationCore::Impl::shownBy(SampleTime from) const {
    return link::replyWindow(from, 0).latest + rx::chirpShownAfter(data_band);
}

// Between two polls the turn's holder listens, so the Disconnect of a station that said Empty need
// not wait for the next Grant: it goes once nothing the peer sends behind that Empty can still
// begin, if the peer reads it before it polls. The peer's Ident in answer confirms it. The held one
// stays for a Grant that shows it was missed, until the last attempt of that Grant is over.
void StationCore::Impl::closeEarly(SampleTime take_until) {
    if (!closing || !closing_between_polls || !mayKey(take_until)) return;
    const SampleTime poll = empty_end + pollAfter(data_band, closing_turns.idleTurns());
    const SampleTime word = session::CallControl::wordFrameSamples(data_band);
    // The key-down, its Ident included, and the latest start of the answer to it.
    const SampleTime over =
        link::replyWindow(session::CallControl::disconnectKeyDownEnd(
                              data_band, take_until + wire::kMaxAnswerLateness + word),
                          closing_timing.my_deaf_after)
            .latest;
    if (over > poll) {
        closing_between_polls = false;
        return;
    }
    // Had the peer missed the Empty, its next attempt is due apart from any poll: it reads the
    // Disconnect before that, or the attempt would have shown its chirp by now. The attempt goes
    // once a reply's chirp would have shown.
    const SampleTime again = closing_turns.nextAttempt();
    const SampleTime read =
        take_until + wire::kMaxAnswerLateness + session::CallControl::longFrameSamples(data_band);
    const bool meets = read > again && step_from < shownBy(again + rx::chirpShownAfter(data_band));
    const SampleTime quiet = shownBy(empty_end + closing_timing.my_deaf_after);
    if (meets || step_from < quiet ||
        !keysNow(std::max(calls->airFreeAt(), turn_held_until), take_until) || !nobodyHeard())
        return;
    calls->sendDisconnectEarly(step_from);
    closed_early = true;
    closing_until = std::min(
        closing_until, closing_turns.grantsOver(
                           poll + link::replyWindow(0, closing_timing.my_deaf_after).latest, word));
    closing_between_polls = false;
}

// A burst of the turn was read, or an answer to one is due: the peer has the turn. A closing
// granter is then a receiver like any: it answers with Close, its Disconnect held.
void StationCore::Impl::turnHeard() {
    session::TurnKeeper& turns = whoseTurn();
    const bool gave = turns.state() == session::TurnState::Granting;
    turns.burstHeard();
    if (!closing) return;
    closing_between_polls = false;
    if (!gave) return;
    calls->air().grantOver();
    calls->retimeDisconnect(kHeldJob);
}

// The operator's stop. Playout has cut the transmitter already, or does at its next period, and
// keys nothing until every key-down handed to it is reported (submitJobs).
void StationCore::Impl::abortCall(std::uint32_t cut) {
    aborted_cut = cut;
    ident_wished_until.reset();
    abandonDial(step_from, TransferEnd::HungUp);
    if (closing) endClosing();
    (void)leaveCall();
    calls->abort();
    dropStaleData();
}

// The closing call is over: its data goes, and rx returns to session's acceptance.
void StationCore::Impl::endClosing() {
    closing = false;
    closing_ask.reset();
    closing_between_polls = false;
    closed_early = false;
    if (data_tx) traceRetirement();
    data_tx.reset();
    data_rx.reset();
    acks_due.clear();
    data_generation.reset();
    file_unidentified.reset();  // reported when the call ended (linkLost, peerEndedTransfer)
    open_turn.reset();
    reapply_acceptance = true;
}

// The peer gives the closing call's station the turn, by the rules of any Grant: the held
// Disconnect is its answer, in an answer's place. One that misses it is never keyed, and the peer's
// grants run out. Or it gives back the turn this station had granted: the Disconnect goes.
bool StationCore::Impl::closingTurnWord(const wire::ControlFrame& frame, SampleTime end) {
    const auto* word = std::get_if<wire::TurnOver>(&frame.body);
    if (!word || lacks(data_band, word->rung)) return false;
    const SampleTime deaf_after = samplesFromMs(word->deaf_after_ms);
    const link::GrantTiming timing =
        grantTiming(data_band, word->rung, deaf_after, closing_timing.my_deaf_after);
    if (!closing_turns.heard(*word, end, timing)) return false;
    const SampleTime free_at = link::replyNotBefore(end, deaf_after);
    if (word->word == wire::TurnWord::Grant) {
        calls->answerWithDisconnect(free_at, closing_turns);
    } else {
        calls->air().grantOver();
        calls->holdJobsUntil(free_at);
    }
    endClosing();
    return true;
}

// A control frame from the closing call's peer. Its Disconnect of this very call (its seq, to this
// station) confirms the Close: the held one goes, the closing call ends, and what session queued (a
// redial) waits until the peer hears again after that Disconnect. A Connect to this station under a
// new seq is a new call: the closing one ends, the held Disconnect goes, and session takes the
// Connect as any. The frame 3 this call still answered at the hang-up gets a Close, once. Anything
// else from the peer, of an earlier call or this one, is swallowed while it closes.
bool StationCore::Impl::closingHeard(const session::Heard& heard) {
    const wire::ControlFrame& frame = heard.frame;
    if (!closing || frame.from != data_peer || frame.to != me) return false;
    const auto* request = std::get_if<wire::Connect>(&frame.body);
    // Another station can share the peer's address: its call is session's, which this one holds.
    if (request && closing_peer.value_or(request->caller) != request->caller) return false;
    const bool connect = request != nullptr;
    if (connect && frame.seq != closing_seq) {
        calls->dropDisconnect(true);
        endClosing();
        return false;
    }
    const SampleTime heard_until = heard.start + heard.samples;
    // The caller went on to its full Connect; a delayed older one says nothing.
    if (connect && closing_ask && heard.start > closing_ask->after) closing_ask.reset();
    if (closing_ask && closing_ask->isIn(heard) && heard.start <= closing_until) {
        closing_ask.reset();
        const auto deaf_after =
            samplesFromMs(std::get<wire::ShortConnect>(frame.body).deaf_after_ms);
        repeatAck(heard.start, link::replyNotBefore(heard_until, deaf_after));
    }
    if (frame.seq == closing_seq && closingTurnWord(frame, heard_until)) return true;
    // It names itself in answer to the Disconnect it heard: session's, which waits for that Ident.
    // At any other time it names itself inside the call, and has heard nothing.
    const auto* ident = std::get_if<wire::Ident>(&frame.body);
    if (closed_early && ident && calls->air().awaits(ident->station, heard.start)) {
        calls->dropDisconnect(true);
        endClosing();
        return false;
    }
    if (!std::holds_alternative<wire::Disconnect>(frame.body) || frame.seq != closing_seq)
        return true;
    // The peer's Ident follows its Disconnect on the same key-down.
    const SampleTime heard_end =
        session::CallControl::disconnectKeyDownEnd(heard.band, heard_until);
    calls->dropDisconnect(true);
    calls->holdJobsUntil(link::replyNotBefore(heard_end, closing_timing.peer_deaf_after));
    endClosing();
    return true;
}

// Whether a closing call holds the link-lost check through `decided_through`: true while one is
// closing. Once the peer surely gave up the closing call ends locally: the held Disconnect goes. A
// Close still planned answers a burst begun inside the lifetime: it keys first (clearing it let a
// queued call key instead).
bool StationCore::Impl::closingHolds(SampleTime decided_through) {
    if (!closing) return false;
    if (closing_turns.state() == session::TurnState::Granting && !calls->disconnectQueued()) {
        endClosing();  // the span passed without a word
        return true;
    }
    if (decided_through > closing_until && acks_due.empty() && keyed.empty()) {
        // A sender's Ident has its place, as after any lost call (lostCallClose).
        calls->dropDisconnect(
            false, data_tx ? calls->closingIdentBy(data_band, last_evidence, kLinkLostSamples)
                           : session::kNoLatest);
        endClosing();
    }
    return true;
}

// Whether work can still go on the air: an answer planned (an ACK or a Close), or a session job. A
// closing call's held Disconnect never keys (closingHolds and closingHeard drop it), but a job
// queued behind it (a redial) does.
bool StationCore::Impl::jobsLeft() const {
    if (!acks_due.empty() || !keyed.empty()) return true;
    return closing ? calls->closingWork() : calls->nextJobAt().has_value();
}

}  // namespace ultra::engine

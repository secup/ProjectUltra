#include "session/call_control.hpp"

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <optional>
#include <utility>
#include <variant>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "base/splitmix64.hpp"
#include "link/callsign_item.hpp"
#include "link/turn_timing.hpp"
#include "tx/control_tx.hpp"
#include "wire/data_frame.hpp"

namespace ultra::session {

namespace {

constexpr std::uint64_t kGolden = 0x9E3779B97F4A7C15ULL;

// A deaf-after as a frame's field carries it, in milliseconds.
std::uint16_t deafMs(SampleTime samples) {
    return static_cast<std::uint16_t>(announcedDeafAfter(samples) / samplesFromMs(1));
}

}  // namespace

CallControl::CallControl(const CallSettings& settings)
    : settings_(settings),
      me_(wire::hashCallsign(settings.me)),
      own_key_(wire::callsignKey(settings.me)),
      callee_key_(own_key_),
      announced_(announcedDeafAfter(settings.deaf_after)),
      rng_(settings.seed ^ (std::uint64_t{me_.value} * kGolden)),
      band_(settings.band),
      first_rung_(settings.data_rung == kNoRung ? kFirstDataRung : settings.data_rung) {
    assert(settings.attempts >= 1);
    assert(settings.data_rung == kNoRung || rungOfCode(settings.data_rung) != nullptr);
    assert(settings.deaf_after >= 0 && settings.deaf_after <= kMaxDeafAfter);
}

Acceptance CallControl::acceptance() const {
    // A callee answering a short call: frame 3 comes from a caller it cannot name yet.
    if (state_ == CallState::Idle || short_ == ShortStep::Answering)
        return answering_ != Answering::Off ? Acceptance::FirstContact : Acceptance::None;
    return Acceptance::FromPeer;
}

void CallControl::endExchange() {
    ++exchange_;
    // The exchange's answers and retries are revoked. A teardown (a Disconnect, a closing Ident)
    // is already committed: it still goes, first, to its call's peer with its call's seq.
    std::erase_if(jobs_, [](const QueuedJob& q) { return !q.teardown; });
    deadline_.reset();
    retry_at_.reset();
    connect_end_.reset();
    stream_bytes_ = 0;
    accepted_bytes_ = 0;
    continued_ = {};
    by_burst_ = false;
    resumes_.reset();
    callee_ident_until_ = 0;  // the call's fallback, no new exchange, keeps it (endShort)
    endShort();
    last_peer_start_ = -1;
    last_peer_snr_db_ = -std::numeric_limits<double>::infinity();
    identified_ = false;
    setup_published_ = false;
    turns_ = TurnKeeper(DataRole::Receiver);
    peer_in_call_ = false;
    setup_.reset();  // a setup not yet taken belongs to the exchange that ended
}

bool CallControl::call(const wire::Callsign& peer, std::size_t stream_bytes, std::uint32_t dial,
                       bool keep_open, const std::optional<wire::ContinuedStream>& continued) {
    assert(dial != 0);
    if (state_ != CallState::Idle) return false;
    const auto address = wire::hashCallsign(peer);
    if (address == me_ || stream_bytes > wire::kStreamLimit) {
        // Even two distinct callsigns can have the same address. Refuse before taking a
        // sequence number or disturbing the previous call's closing identification.
        events_.push_back(CallEvent{CallEventKind::CallFailed, address, 0, configuredRung(),
                                    std::nullopt, false, std::nullopt, dial});
        return false;
    }
    endWaiting();
    endExchange();
    band_ = settings_.band;
    state_ = CallState::Calling;
    peer_ = address;
    called_ = peer;
    dial_ = dial;
    stream_bytes_ = stream_bytes;
    continued_.stream = continued;
    peer_callsign_ = peer;
    callee_key_ = wire::callsignKey(peer);
    drawSeq();
    attempt_ = 0;
    short_attempt_ = 0;
    emit(CallEventKind::Calling);
    keep_open_ = keep_open;
    // Both ends of a call kept open pick their queue, and deliver, by the other's proven callsign:
    // only the full exchange carries both. It alone says what a stream goes on with.
    if (settings_.short_attempts > 0 && !keep_open && !continued &&
        link::fitsBehindCallsign(stream_bytes))
        sendCallSignature(0);
    else
        sendConnect(0);
    return state_ == CallState::Calling;  // encoding failure returns to Idle
}

void CallControl::hangUp(CallClose close) {
    if (state_ == CallState::Idle) return;
    // An answer already on the air will connect the caller: it gets a Disconnect, as a call that
    // is up does. An answer not yet taken dies with the exchange, unsent.
    const bool answer_on_air =
        state_ == CallState::Answered &&
        (onAir(ControlJob::ConnectAck) || onAir(ControlJob::ShortConnectAck));
    // A first burst may have connected its callee, whose answer was lost.
    const bool connected = state_ == CallState::Connected || answer_on_air || by_burst_;
    // Past the first hand-over only the turn's holder may close, and not into a grant's span; or
    // the station just granted it, in place of an answer.
    const bool closes =
        connected && (close.ending == CallClose::Ending::Receiving || turns_.turn() == 0 ||
                      turns_.holds() || turns_.mayDecline(peer_free_at_));
    holds_.holdForGrant(turns_.fence().value_or(0));
    const TurnKeeper turns = turns_;
    leaveReplyTurn();
    endExchange();
    state_ = CallState::Idle;
    peer_in_call_ = connected;
    // The Disconnect names this station behind it: it leaves the frequency identified.
    if (closes) {
        if (!queue(ControlJob::Disconnect, {wire::Disconnect{}, ident()}, peer_free_at_)) return;
        if (turns.mayDecline(peer_free_at_)) answerWithDisconnect(peer_free_at_, turns);
    } else if (close.ending != CallClose::Ending::Unnamed) {
        identifyAtEnd(peer_free_at_, close.start_by);
    }
    emit(CallEventKind::Disconnected);
}

// A new call takes a new seq, never the last exchange's: a late answer to it opens nothing. They
// count up from a random start, so none comes back while a peer that missed the Disconnect still
// holds its call: it would take the Connect as a retry and answer with that call's frames.
void CallControl::drawSeq() {
    const auto drawn = own_seq_ ? *own_seq_ + 1U : splitmix64Next(rng_);
    auto next = static_cast<std::uint16_t>(drawn);
    if (next == seq_) ++next;  // the last exchange's, which its caller chose
    own_seq_ = next;
    seq_ = next;
}

void CallControl::sendConnect(SampleTime not_before) {
    wire::Connect connect{};
    connect.caller = settings_.me;
    connect.waveform_mask = catalogWaveformMask(band_);  // every rung's: a call has no type
    connect.forced_rung = settings_.data_rung;           // kNoRung: the answerer picks
    connect.deaf_after_ms = deafMs(settings_.deaf_after);
    connect.payload_bytes =
        by_burst_ ? shortPayloadBytes() : wire::announcedPayloadBytes(stream_bytes_);
    connect.callsign_item = by_burst_;
    connect.continued = continued_.stream;
    ++attempt_;
    queue(ControlJob::Connect, {connect}, not_before);
}

void CallControl::heard(const Heard& heard) {
    const wire::ControlFrame& frame = heard.frame;
    if (frame.to != me_) return;
    if (std::holds_alternative<wire::Connect>(frame.body)) onConnect(heard);
    if (std::holds_alternative<wire::ConnectAck>(frame.body)) onConnectAck(heard);
    if (std::holds_alternative<wire::Disconnect>(frame.body)) onDisconnect(heard);
    if (std::holds_alternative<wire::Ident>(frame.body)) onIdent(heard);
    if (std::holds_alternative<wire::TurnOver>(frame.body)) onTurnOver(heard);
    if (std::holds_alternative<wire::ShortConnect>(frame.body)) onShortConnect(heard);
    if (std::holds_alternative<wire::ShortConnectAck>(frame.body)) onShortConnectAck(heard);
}

void CallControl::notePeer(const Heard& heard, std::uint16_t deaf_after_ms) {
    last_peer_start_ = std::max(last_peer_start_, heard.start);
    last_peer_snr_db_ = heard.channel_snr_db;
    peer_deaf_after_ = samplesFromMs(deaf_after_ms);
    peer_free_at_ = peerFreeAfter(heard.start + heard.samples);
}

void CallControl::onConnect(const Heard& heard) {
    const wire::ControlFrame& frame = heard.frame;
    // A full Connect can pass its CRC even when a named Ident cannot address the pair.
    if (frame.from == me_) return;
    const auto& request = std::get<wire::Connect>(frame.body);
    const SampleTime due =
        link::replyNotBefore(heard.start + heard.samples, samplesFromMs(request.deaf_after_ms));
    holds_.calledBy(request.caller, due);
    // Its callsign decides where it is known: another station can share the address.
    const bool from_peer =
        frame.from == peer_ && peer_callsign_.value_or(request.caller) == request.caller;
    const bool answering = state_ == CallState::Answered || state_ == CallState::Connected;
    if (from_peer && answering && frame.seq == seq_) {
        answerAgain(heard);
        return;
    }
    // Both called each other: the lower hash answers.
    const bool calling_peer = state_ == CallState::Calling && request.caller == called_;
    // On another band it hears nothing of ours: it is answered if ours has not gone out.
    const bool off_band = heard.band != band_;
    if (calling_peer && off_band && (!callUnsent() || !canAnswerCrossed(heard))) return;
    const bool crossed = calling_peer && (off_band || me_.value < peer_.value);
    if (calling_peer && (!crossed || !canAnswerCrossed(heard))) {
        waitForCrossedAnswer(heard);
        return;
    }
    // The peer called anew (it lost the session), after the exchange's latest frame from it.
    const bool renewed = answering && from_peer && heard.start > last_peer_start_;
    // A caller that receives no rung of the band cannot be served: no answer.
    const std::uint8_t offered = servable(heard.band, request.waveform_mask);
    if (!mostRobustHeld(offered)) return;
    if (!crossed && !renewed && !answersCall(heard, due)) return;
    // A renewed call ends the session the operator saw open.
    if (renewed && state_ == CallState::Connected) emit(CallEventKind::Disconnected);
    // The higher hash never answers a crossed call: our Connect still on the air awaits no reply.
    for (TakenJob& job : taken_)
        if (crossed && job.exchange == exchange_) job.answered = true;
    endExchange();
    becomeAnswerer(heard.band);
    peer_ = frame.from;
    seq_ = frame.seq;
    notePeer(heard, request.deaf_after_ms);
    identify(request.caller);
    accepted_bytes_ = request.payload_bytes;
    callsign_item_ = request.callsign_item;
    continued_ = {request.continued, heard.continue_at};
    first_rung_ = connectRung(heard, offered, request.forced_rung, request.payload_bytes);
    queueAck();  // the rung is picked once a call: a repeated answer repeats it
}

// This station answers a call to it, on the band it came on: the call's frames are sealed to its
// own callsign.
void CallControl::becomeAnswerer(Band band) {
    if (state_ == CallState::Calling) emit(CallEventKind::Yielded);
    endWaiting();
    band_ = band;
    state_ = CallState::Answered;
    called_.reset();
    dial_ = 0;
    peer_callsign_.reset();  // a short call's caller names itself after frame 4
    callee_key_ = own_key_;
}

void CallControl::answerAgain(const Heard& heard) {
    // The caller's retry: our ConnectAck was missed. One reception of one chirp is answered once,
    // and an answer still waiting to be taken covers it.
    if (heard.start <= last_peer_start_ || ackWaiting()) return;
    may_be_asked_ = false;
    notePeer(heard, std::get<wire::Connect>(heard.frame.body).deaf_after_ms);
    queueAck();
}

bool CallControl::ackWaiting() const {
    return std::any_of(jobs_.begin(), jobs_.end(), [this](const QueuedJob& q) {
        return q.kind == ControlJob::ConnectAck && q.exchange == exchange_;
    });
}

void CallControl::queueAck() {
    // The ConnectAck starts on the air no earlier than the caller hears again.
    wire::ConnectAck ack{};
    ack.answerer = settings_.me;
    ack.rung = first_rung_;
    ack.deaf_after_ms = deafMs(settings_.deaf_after);
    ack.continue_at = continued_.at;
    queue(ControlJob::ConnectAck, {ack}, peer_free_at_);
}

bool CallControl::onAir(ControlJob kind) const {
    return std::any_of(taken_.begin(), taken_.end(), [this, kind](const TakenJob& t) {
        return t.kind == kind && t.exchange == exchange_;
    });
}

void CallControl::onConnectAck(const Heard& heard) {
    const wire::ControlFrame& frame = heard.frame;
    if (state_ != CallState::Calling || frame.from != peer_ || frame.seq != seq_) return;
    // The station called answers, by its callsign (the frame's key already bound it).
    const wire::ConnectAck& ack = std::get<wire::ConnectAck>(frame.body);
    if (ack.answerer != called_ || lacks(band_, ack.rung)) return;
    // The call is answered: a retry waiting for its slot, or queued, is dropped.
    const bool named = by_burst_;
    const auto bytes = named ? shortPayloadBytes() : wire::announcedPayloadBytes(stream_bytes_);
    const auto continued = continued_.stream;
    endExchange();
    if (continued)
        continued_ = {continued, ack.continue_at > continued->start ? ack.continue_at : 0};
    callsign_item_ = named;
    notePeer(heard, ack.deaf_after_ms);
    // The answer's rung; an answer naming none of the catalog's leaves this station's.
    first_rung_ = rungOfCode(ack.rung) != nullptr ? ack.rung : configuredRung();
    identify(ack.answerer);  // a ConnectAck carries the answerer's callsign
    state_ = CallState::Connected;
    publishSetup(DataRole::Sender, bytes);
    if (setup_) setup_->restarts = named;
    emit(CallEventKind::Connected);
}

void CallControl::sent(const Sent& sent) {
    if (taken_.empty()) return;
    const TakenJob taken = taken_.front();
    taken_.pop_front();
    if (sent.skipped) {
        skipped(taken);
        return;
    }
    // On the air, in order: a frame carrying this station's callsign (a Connect, ConnectAck, Ident,
    // or a Disconnect with its Ident) identifies it; any other owes an Ident at the call's end.
    const bool names_me = taken.kind == ControlJob::Connect ||
                          taken.kind == ControlJob::ConnectAck || taken.kind == ControlJob::Ident ||
                          taken.kind == ControlJob::Disconnect;
    naming_.keyed(names_me && sent.whole, sent.frame_end);
    // A Disconnect cut short may have lost its Ident: it goes once more, alone. A closing Ident
    // cut short is not retried (a fault that persists would loop): the next end owes it.
    // The peer's own Ident may follow either: a redial waits until that is over.
    if (taken.kind == ControlJob::Disconnect || taken.answerable) {
        const SampleTime latest = replyLatest(sent, announced_);
        holds_.awaitIdent(taken.peer, latest, missedAnswerOver(taken.band, latest),
                          peer_deaf_after_);
    }
    if (taken.kind == ControlJob::Disconnect) {
        if (!sent.whole) identifyAtEnd(sent.hears_again);
        return;
    }
    if (taken.kind == ControlJob::TurnOver) {
        turnSent(taken, sent);
        return;
    }
    shortSent(taken, sent);
    if (taken.kind == ControlJob::Ident && taken.exchange == exchange_)
        naming_.askEnds(namingAnswerOver(replyLatest(sent, announced_)));
    if (taken.exchange != exchange_) {
        if (taken.kind == ControlJob::Connect && !taken.answered && mayHaveBeenRead(taken, sent))
            holdJobsUntil(missedAnswerOver(taken.band, replyLatest(sent, announced_)));
        if (state_ == CallState::Idle && taken.kind != ControlJob::Ident) identifyAtEnd(0);
        return;
    }
    if (taken.kind == ControlJob::Connect && state_ == CallState::Calling) {
        // The peer waits for the deaf-after the Connect announced, which may exceed the actual;
        // its answer starts inside link's reply window past that. A crossed wait already set
        // keeps the later of the two.
        deadline_ = std::max(deadline_.value_or(0), replyLatest(sent, announced_));
        connect_end_ = sent.frame_end;
    }
    if (taken.kind == ControlJob::ConnectAck && state_ == CallState::Answered) {
        state_ = CallState::Connected;
        emit(CallEventKind::Connected);
    }
}

void CallControl::advance(SampleTime decided_through) {
    expireWaiting(decided_through);
    holds_.advance(decided_through);
    if (short_ != ShortStep::None && short_ != ShortStep::Accepting) {
        // After a first burst either answer may come: the tone ACK's window must have closed too.
        const bool ack_open = askingAfterBurst() && burst_answer_;
        if (deadline_ && decided_through > *deadline_ && !ack_open)
            shortTimeOut(*deadline_, decided_through);
        return;
    }
    if (state_ != CallState::Calling) return;
    if (deadline_ && decided_through > *deadline_) timeOut(*deadline_, decided_through);
    if (retry_at_ && decided_through >= *retry_at_) {
        const SampleTime at = *retry_at_;
        retry_at_.reset();
        sendConnect(std::max(at, peer_free_at_));  // the identical Connect, once the peer hears
    }
}

void CallControl::timeOut(SampleTime deadline, SampleTime decided_through) {
    leaveReplyTurn();
    deadline_.reset();
    if (attempt_ >= settings_.attempts) {
        endExchange();
        state_ = CallState::Idle;
        emit(CallEventKind::CallFailed);
        identifyAtEnd(std::max(decided_through, missedAnswerOver(band_, deadline)));
        return;
    }
    // The retry waits, cancellable, in one of kBackoffSlots exchange-long slots counted from the
    // first moment it may key: never before an answer we missed could have ended and its sender
    // heard again. That answer started by the deadline and lasts a long frame at most; its
    // sender's deaf-after is unknown here (unheard), so the wire's bound stands in for it. Air
    // time, not decision progress, which jumps as the receiver's pending chirps resolve. The
    // slots count from the end of every hold on the air (leaveReplyTurn), the callee's Ident after
    // a short attempt included: a hold past them would close up two callers' slots.
    const auto slot = static_cast<SampleTime>(splitmix64Next(rng_) % kBackoffSlots);
    retry_at_ = std::max(decided_through, airFreeAt()) + slot * exchangeSamples(band_, announced_);
}

}  // namespace ultra::session

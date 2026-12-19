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

constexpr std::uint64_t kBackoffSlots = 2;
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
      first_rung_(settings.data_rung == kNoRung ? kFirstDataRung : settings.data_rung) {
    assert(settings.attempts >= 1);
    assert(settings.data_rung == kNoRung || rungOfCode(settings.data_rung) != nullptr);
    assert(settings.deaf_after >= 0 && settings.deaf_after <= kMaxDeafAfter);
}

void CallControl::takeCalls(bool on) {
    taking_calls_ = on;
}

Acceptance CallControl::acceptance() const {
    // A callee answering a short call: frame 3 comes from a caller it cannot name yet.
    if (state_ == CallState::Idle || short_ == ShortStep::Answering)
        return taking_calls_ ? Acceptance::FirstContact : Acceptance::None;
    return Acceptance::FromPeer;
}

void CallControl::endExchange() {
    ++exchange_;
    // The exchange's answers and retries are revoked. A teardown (a Disconnect, a closing Ident)
    // is already committed: it still goes, first, to its call's peer with its call's seq.
    std::erase_if(jobs_, [](const Queued& q) { return !q.teardown; });
    deadline_.reset();
    retry_at_.reset();
    connect_end_.reset();
    stream_bytes_ = 0;
    accepted_bytes_ = 0;
    endShort();
    last_peer_start_ = -1;
    identified_ = false;
    setup_published_ = false;
    setup_.reset();  // a setup not yet taken belongs to the exchange that ended
}

bool CallControl::call(const wire::Callsign& peer, std::size_t stream_bytes) {
    if (state_ != CallState::Idle) return false;
    const auto address = wire::hashCallsign(peer);
    if (address == me_ || stream_bytes > wire::kStreamLimit) {
        // Even two distinct callsigns can have the same address. Refuse before taking a
        // sequence number or disturbing the previous call's closing identification.
        events_.push_back(
            CallEvent{CallEventKind::CallFailed, address, 0, configuredRung(), std::nullopt});
        return false;
    }
    endExchange();
    state_ = CallState::Calling;
    peer_ = address;
    called_ = peer;
    stream_bytes_ = stream_bytes;
    peer_callsign_ = peer;
    callee_key_ = wire::callsignKey(peer);
    drawSeq();
    attempt_ = 0;
    short_attempt_ = 0;
    emit(CallEventKind::Calling);
    if (settings_.short_attempts > 0 &&
        stream_bytes <= wire::kStreamLimit - link::kCallsignItemBytes)
        sendCallSignature(0);
    else
        sendConnect(0);
    return state_ == CallState::Calling;  // encoding failure returns to Idle
}

void CallControl::hangUp() {
    if (state_ == CallState::Idle) return;
    // An answer already on the air will connect the caller: it gets a Disconnect, as a call that
    // is up does. An answer not yet taken dies with the exchange, unsent.
    const bool answer_on_air =
        state_ == CallState::Answered &&
        (onAir(ControlJob::ConnectAck) || onAir(ControlJob::ShortConnectAck));
    const bool connected = state_ == CallState::Connected || answer_on_air;
    leaveReplyTurn();
    endExchange();
    state_ = CallState::Idle;
    // The Disconnect names this station behind it: it leaves the frequency identified.
    if (connected) {
        if (!queue(ControlJob::Disconnect, {wire::Disconnect{}, ident()}, peer_free_at_)) return;
    } else {
        identifyAtEnd(peer_free_at_);
    }
    emit(CallEventKind::Disconnected);
}

// A new call takes a new seq, never the last exchange's: a late answer to it opens nothing.
void CallControl::drawSeq() {
    const std::uint16_t previous = seq_;
    do {
        seq_ = static_cast<std::uint16_t>(splitmix64Next(rng_));
    } while (seq_ == previous);
}

void CallControl::sendConnect(SampleTime not_before) {
    wire::Connect connect{};
    connect.caller = settings_.me;
    connect.waveform_mask = catalogWaveformMask();  // every rung's waveform: a call has no type
    connect.forced_rung = settings_.data_rung;      // kNoRung: the answerer picks
    connect.deaf_after_ms = deafMs(settings_.deaf_after);
    connect.payload_bytes = wire::announcedPayloadBytes(stream_bytes_);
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
    if (std::holds_alternative<wire::ShortConnect>(frame.body)) onShortConnect(heard);
    if (std::holds_alternative<wire::ShortConnectAck>(frame.body)) onShortConnectAck(heard);
}

// The peer's Ident within its exchange: its callsign hashes to its address (wire's parse). An
// accepted Ident is the peer heard, like any of its control frames: the latest frame start the
// engine's link-lost timer reads (engine.md, Activity is not progress).
void CallControl::onIdent(const Heard& heard) {
    const bool in_call = state_ == CallState::Answered || state_ == CallState::Connected;
    if (!in_call || heard.frame.from != peer_ || heard.frame.seq != seq_) return;
    const auto& proof = std::get<wire::Ident>(heard.frame.body);
    if (peer_callsign_ && proof.station != *peer_callsign_) return;
    if (proof.peer && *proof.peer != settings_.me) return;
    // A public name constrains a required callsign item. Only the item releases provisional DATA.
    if (short_ == ShortStep::Accepting && callsign_item_)
        peer_callsign_ = proof.station;
    else
        identify(proof.station);
    last_peer_start_ = std::max(last_peer_start_, heard.start);
}

void CallControl::notePeer(const Heard& heard, std::uint16_t deaf_after_ms) {
    last_peer_start_ = std::max(last_peer_start_, heard.start);
    peer_deaf_after_ = samplesFromMs(deaf_after_ms);
    peer_free_at_ = peerFreeAfter(heard.start + heard.samples);
}

void CallControl::onConnect(const Heard& heard) {
    const wire::ControlFrame& frame = heard.frame;
    // A full Connect can pass its CRC even when a named Ident cannot address the pair.
    if (frame.from == me_) return;
    const bool from_peer = frame.from == peer_;
    const bool answering = state_ == CallState::Answered || state_ == CallState::Connected;
    if (from_peer && answering && frame.seq == seq_) {
        answerAgain(heard);
        return;
    }
    // A callee still waiting for a short call's frame 3 takes the full Connect that replaces it.
    const bool idle_call =
        (state_ == CallState::Idle || short_ == ShortStep::Answering) && taking_calls_;
    // Both called each other: the lower hash answers, the higher waits for that answer.
    const bool calling_peer = state_ == CallState::Calling && from_peer;
    const bool crossed = calling_peer && me_.value < peer_.value;
    if (calling_peer && (!crossed || !canAnswerCrossed(heard))) {
        waitForCrossedAnswer(heard);
        return;
    }
    // The peer called anew (it lost the session): a new call, never an older Connect than the
    // exchange's latest frame from it.
    const bool renewed = answering && from_peer && heard.start > last_peer_start_;
    // A caller that receives no rung of the catalog cannot be served: no answer.
    const auto& request = std::get<wire::Connect>(frame.body);
    if ((!idle_call && !crossed && !renewed) || !mostRobustHeld(request.waveform_mask)) return;
    // A renewed call ends the session the operator saw open.
    if (renewed && state_ == CallState::Connected) emit(CallEventKind::Disconnected);
    endExchange();
    becomeAnswerer();
    peer_ = frame.from;
    seq_ = frame.seq;
    notePeer(heard, request.deaf_after_ms);
    identify(request.caller);
    accepted_bytes_ = request.payload_bytes;
    first_rung_ =
        connectRung(heard, request.waveform_mask, request.forced_rung, request.payload_bytes);
    queueAck();  // the rung is picked once a call: a repeated answer repeats it
}

// This station answers a call to it: the call's frames are sealed to its own callsign.
void CallControl::becomeAnswerer() {
    state_ = CallState::Answered;
    called_.reset();
    peer_callsign_.reset();  // a short call's caller names itself after frame 4
    callee_key_ = own_key_;
}

void CallControl::answerAgain(const Heard& heard) {
    // The caller's retry: our ConnectAck was missed. One reception of one chirp is answered once,
    // and an answer still waiting to be taken covers it.
    if (heard.start <= last_peer_start_ || ackWaiting()) return;
    notePeer(heard, std::get<wire::Connect>(heard.frame.body).deaf_after_ms);
    queueAck();
}

bool CallControl::ackWaiting() const {
    return std::any_of(jobs_.begin(), jobs_.end(), [this](const Queued& q) {
        return q.kind == ControlJob::ConnectAck && q.exchange == exchange_;
    });
}

void CallControl::queueAck() {
    // The ConnectAck starts on the air no earlier than the caller hears again.
    wire::ConnectAck ack{};
    ack.answerer = settings_.me;
    ack.rung = first_rung_;
    ack.deaf_after_ms = deafMs(settings_.deaf_after);
    queue(ControlJob::ConnectAck, {ack}, peer_free_at_);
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
    const bool could_have_heard =
        connect_end_ &&
        heard.start <= *connect_end_ + kReplyGuard + settings_.reply_slack + link::kRoundTrip;
    deadline_ = heard.start + heard.samples + kReplyGuard + settings_.reply_slack;
    if (could_have_heard || attempt_ >= settings_.attempts) return;
    deadline_.reset();
    sendConnect(peer_free_at_);
}

bool CallControl::onAir(ControlJob kind) const {
    return std::any_of(taken_.begin(), taken_.end(), [this, kind](const Taken& t) {
        return t.kind == kind && t.exchange == exchange_;
    });
}

void CallControl::onConnectAck(const Heard& heard) {
    const wire::ControlFrame& frame = heard.frame;
    if (state_ != CallState::Calling || frame.from != peer_ || frame.seq != seq_) return;
    // The station called answers, by its callsign (the frame's key already bound it).
    const wire::ConnectAck& ack = std::get<wire::ConnectAck>(frame.body);
    if (ack.answerer != called_) return;
    // The call is answered: a retry waiting for its slot, or queued, is dropped.
    const auto bytes = wire::announcedPayloadBytes(stream_bytes_);
    endExchange();
    notePeer(heard, ack.deaf_after_ms);
    // The answer's rung; an answer naming none of the catalog's leaves this station's.
    first_rung_ = rungOfCode(ack.rung) != nullptr ? ack.rung : configuredRung();
    identify(ack.answerer);  // a ConnectAck carries the answerer's callsign
    state_ = CallState::Connected;
    publishSetup(CallRole::Caller, bytes);
    emit(CallEventKind::Connected);
}

void CallControl::onDisconnect(const Heard& heard) {
    const wire::ControlFrame& frame = heard.frame;
    if (state_ == CallState::Idle || frame.from != peer_ || frame.seq != seq_) return;
    endExchange();
    emit(CallEventKind::Disconnected);
    state_ = CallState::Idle;
    // The closer's Ident follows its Disconnect on the same key-down: this station's waits until
    // the closer hears again after it.
    holdJobsUntil(peerFreeAfter(disconnectKeyDownEnd(heard.start + heard.samples)));
    identifyAtEnd(0);
}

void CallControl::sent(const Sent& sent) {
    if (taken_.empty()) return;
    const Taken taken = taken_.front();
    taken_.pop_front();
    // On the air, in order: a frame carrying this station's callsign (a Connect, ConnectAck, Ident,
    // or a Disconnect with its Ident) identifies it; any other owes an Ident at the call's end.
    const bool names_me = taken.kind == ControlJob::Connect ||
                          taken.kind == ControlJob::ConnectAck || taken.kind == ControlJob::Ident ||
                          taken.kind == ControlJob::Disconnect;
    owes_ident_ = !names_me || !sent.whole;
    // A Disconnect cut short may have lost its Ident: it goes once more, alone. A closing Ident
    // cut short is not retried (a fault that persists would loop): the next end owes it.
    if (taken.kind == ControlJob::Disconnect) {
        holdJobsUntil(missedAnswerOver(replyLatest(sent, announced_)));
        if (!sent.whole) identifyAtEnd(sent.hears_again);
        return;
    }
    shortSent(taken, sent);
    if (taken.exchange != exchange_) {
        if (taken.kind == ControlJob::Connect)
            holdJobsUntil(missedAnswerOver(replyLatest(sent, announced_)));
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
    if (short_ != ShortStep::None && short_ != ShortStep::Accepting) {
        if (deadline_ && decided_through > *deadline_) shortTimeOut(*deadline_, decided_through);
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
        identifyAtEnd(std::max(decided_through, missedAnswerOver(deadline)));
        return;
    }
    // The retry waits, cancellable, in one of kBackoffSlots exchange-long slots counted from the
    // first moment it may key: never before an answer we missed could have ended and its sender
    // heard again. That answer started by the deadline and lasts a long frame at most; its
    // sender's deaf-after is unknown here (unheard), so the wire's bound stands in for it. Air
    // time, not decision progress, which jumps as the receiver's pending chirps resolve. The
    // slots stay a whole exchange apart, so two callers on different slots never overlap.
    const auto slot = static_cast<SampleTime>(splitmix64Next(rng_) % kBackoffSlots);
    retry_at_ = std::max(decided_through, missedAnswerOver(deadline)) + slot * exchangeSamples();
}

void CallControl::retimeDisconnect(SampleTime not_before) {
    for (Queued& queued : jobs_)
        if (queued.kind == ControlJob::Disconnect) {
            queued.job.not_before = not_before;
            return;
        }
}

void CallControl::dropDisconnect() {
    std::erase_if(jobs_, [](const Queued& q) { return q.kind == ControlJob::Disconnect; });
    identifyAtEnd(0);
}

}  // namespace ultra::session

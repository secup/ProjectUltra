#include "session/call_control.hpp"

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <optional>
#include <utility>
#include <variant>

#include "base/rung.hpp"
#include "base/splitmix64.hpp"
#include "rate/connect_pick.hpp"
#include "rate/ladder_rate.hpp"
#include "tx/control_tx.hpp"

namespace ultra::session {

namespace {

constexpr SampleTime kSamplesPerMs = 48;
constexpr std::uint64_t kBackoffSlots = 2;
constexpr std::uint64_t kGolden = 0x9E3779B97F4A7C15ULL;

// A deaf-after as a frame carries it: whole ticks, rounded up.
std::uint16_t deafMs(SampleTime samples) {
    constexpr SampleTime kTick = SampleTime{wire::kDeafTickMs} * kSamplesPerMs;
    const SampleTime ticks = (samples + kTick - 1) / kTick;
    return static_cast<std::uint16_t>(ticks * wire::kDeafTickMs);
}

}  // namespace

CallControl::CallControl(const CallSettings& settings)
    : settings_(settings),
      me_(wire::hashCallsign(settings.me)),
      own_key_(wire::callsignKey(settings.me)),
      callee_key_(own_key_),
      announced_(SampleTime{deafMs(settings.deaf_after)} * kSamplesPerMs),
      rng_(settings.seed ^ (std::uint64_t{me_.value} * kGolden)),
      first_rung_(settings.data_rung == kNoRung ? kFirstDataRung : settings.data_rung) {
    assert(settings.attempts >= 1);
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
    // The exchange's answers and retries are revoked. A Disconnect is a teardown already
    // committed: it still goes, first, to its call's peer with its call's seq.
    std::erase_if(jobs_, [](const Queued& q) { return q.kind != ControlJob::Disconnect; });
    deadline_.reset();
    retry_at_.reset();
    connect_end_.reset();
    endShort();
    last_peer_start_ = -1;
    identified_ = false;
    setup_published_ = false;
    setup_.reset();  // a setup not yet taken belongs to the exchange that ended
}

void CallControl::call(const wire::Callsign& peer) {
    if (state_ != CallState::Idle) return;
    endExchange();
    state_ = CallState::Calling;
    peer_ = wire::hashCallsign(peer);
    called_ = peer;
    callee_key_ = wire::callsignKey(peer);
    drawSeq();
    attempt_ = 0;
    short_attempt_ = 0;
    emit(CallEventKind::Calling);
    if (settings_.short_attempts > 0)
        sendCallSignature(0);
    else
        sendConnect(0);
}

void CallControl::hangUp() {
    if (state_ == CallState::Idle) return;
    // An answer already on the air will connect the caller: it gets a Disconnect, as a call that
    // is up does. An answer not yet taken dies with the exchange, unsent.
    const bool answer_on_air =
        state_ == CallState::Answered &&
        (onAir(ControlJob::ConnectAck) || onAir(ControlJob::ShortConnectAck));
    const bool connected = state_ == CallState::Connected || answer_on_air;
    endExchange();
    if (connected) queue(ControlJob::Disconnect, wire::Disconnect{}, peer_free_at_);
    emit(CallEventKind::Disconnected);
    state_ = CallState::Idle;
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
    ++attempt_;
    queue(ControlJob::Connect, connect, not_before);
}

void CallControl::queue(ControlJob kind, const wire::FrameBody& body, SampleTime not_before,
                        std::optional<wire::ControlCode> code) {
    wire::ControlFrame frame{};
    frame.seq = seq_;
    frame.from = me_;
    frame.to = peer_;
    frame.body = body;
    tx::TxJob job;
    job.not_before = peer_ == deaf_peer_ ? std::max(not_before, deaf_peer_until_) : not_before;
    auto encoded = tx::controlTxFrame(frame, tx::kControlModulation, code, callee_key_);
    assert(encoded.has_value());
    if (!encoded) return;
    job.frames.push_back(std::move(*encoded));
    jobs_.push_back(Queued{kind, exchange_, std::move(job), code, peer_});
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
    identify();
    last_peer_start_ = std::max(last_peer_start_, heard.start);
}

void CallControl::notePeer(const Heard& heard, std::uint16_t deaf_after_ms) {
    last_peer_start_ = std::max(last_peer_start_, heard.start);
    peer_deaf_after_ = SampleTime{deaf_after_ms} * kSamplesPerMs;
    peer_free_at_ = peerFreeAfter(heard.start + heard.samples);
}

void CallControl::onConnect(const Heard& heard) {
    const wire::ControlFrame& frame = heard.frame;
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
    if (calling_peer && !crossed) {
        waitForCrossedAnswer(heard);
        return;
    }
    // The peer called anew (it lost the session): a new call, never an older Connect than the
    // exchange's latest frame from it.
    const bool renewed = answering && from_peer && heard.start > last_peer_start_;
    if (!idle_call && !crossed && !renewed) return;
    // A renewed call ends the session the operator saw open.
    if (renewed && state_ == CallState::Connected) emit(CallEventKind::Disconnected);
    endExchange();
    becomeAnswerer();
    peer_ = frame.from;
    seq_ = frame.seq;
    notePeer(heard, std::get<wire::Connect>(frame.body).deaf_after_ms);
    identify();                        // a Connect carries the caller's callsign
    first_rung_ = connectRung(heard);  // once a call: a repeated answer repeats it
    queueAck();
}

// The long call's data rung (session.md, The connect pick): the caller's forced rung, else this
// station's, else rate's pick on the Connect's reading over the rungs the caller receives.
RungCode CallControl::connectRung(const Heard& heard) const {
    const wire::Connect& connect = std::get<wire::Connect>(heard.frame.body);
    if (maskHolds(connect.waveform_mask, connect.forced_rung)) return connect.forced_rung;
    if (settings_.data_rung != kNoRung || !settings_.full_rate) return configuredRung();
    const rate::LadderRate full_rate = rate::ladderOf([&](RungCode rung) {
        return maskHolds(connect.waveform_mask, rung) ? settings_.full_rate(rung, peer_deaf_after_)
                                                      : 0.0;
    });
    return rate::connectPick(heard.channel_snr_db, full_rate).value_or(kFirstDataRung);
}

// This station answers a call to it: the call's frames are sealed to its own callsign.
void CallControl::becomeAnswerer() {
    state_ = CallState::Answered;
    called_.reset();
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
    queue(ControlJob::ConnectAck, ack, peer_free_at_);
}

void CallControl::waitForCrossedAnswer(const Heard& heard) {
    notePeer(heard, std::get<wire::Connect>(heard.frame.body).deaf_after_ms);
    retry_at_.reset();
    // An untaken Connect never reached the air: it gives its attempt back.
    const std::size_t untaken = std::erase_if(jobs_, [this](const Queued& q) {
        return q.kind == ControlJob::Connect && q.exchange == exchange_;
    });
    attempt_ -= static_cast<int>(untaken);
    // The lower hash answers right after its own Connect if it heard ours. A Connect it started
    // later than an answer could, it called instead of answering: it never heard ours. Ours
    // goes again once it hears again, if the attempts allow; otherwise wait for its answer from
    // the end of the Connect just heard, with no retry before it. A Connect of ours taken but not
    // yet reported is on the air now, after the one heard began: the peer may be answering it.
    // Ours on the air: its report sets the deadline, from its end - none may run out before.
    if (onAir(ControlJob::Connect)) {
        deadline_.reset();
        return;
    }
    const bool could_have_heard =
        connect_end_ && heard.start <= *connect_end_ + kReplyGuard + settings_.reply_slack;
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
    endExchange();
    notePeer(heard, ack.deaf_after_ms);
    // The answer's rung; an answer naming none of the catalog's leaves this station's.
    first_rung_ = rungOfCode(ack.rung) != nullptr ? ack.rung : configuredRung();
    identify();  // a ConnectAck carries the answerer's callsign
    state_ = CallState::Connected;
    publishSetup(CallRole::Caller);
    emit(CallEventKind::Connected);
}

void CallControl::onDisconnect(const Heard& heard) {
    const wire::ControlFrame& frame = heard.frame;
    if (state_ == CallState::Idle || frame.from != peer_ || frame.seq != seq_) return;
    endExchange();
    emit(CallEventKind::Disconnected);
    state_ = CallState::Idle;
}

void CallControl::sent(const Sent& sent) {
    if (taken_.empty()) return;
    const Taken taken = taken_.front();
    taken_.pop_front();
    if (taken.exchange != exchange_) return;  // an ended exchange's: only the order is kept
    shortSent(taken.kind, sent);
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
    deadline_.reset();
    if (attempt_ >= settings_.attempts) {
        endExchange();
        state_ = CallState::Idle;
        emit(CallEventKind::CallFailed);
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
}

void CallControl::holdJobsUntil(wire::StationHash peer, SampleTime free_at) {
    deaf_peer_ = peer;
    deaf_peer_until_ = free_at;
    for (Queued& queued : jobs_)
        if (queued.to == peer) queued.job.not_before = std::max(queued.job.not_before, free_at);
}

bool CallControl::jobsBesidesDisconnect() const {
    return std::any_of(jobs_.begin(), jobs_.end(),
                       [](const Queued& q) { return q.kind != ControlJob::Disconnect; });
}

std::optional<SampleTime> CallControl::nextJobAt() const {
    if (jobs_.empty()) return std::nullopt;
    return jobs_.front().job.not_before;
}

void CallControl::publishSetup(CallRole role) {
    if (setup_published_) return;  // a repeated answer, same call
    setup_published_ = true;
    setup_ = DataSetup{.role = role,
                       .peer = peer_,
                       .seq = seq_,
                       .generation = exchange_,
                       .first_rung = first_rung_,
                       .deaf_after = announced_,
                       .peer_deaf_after = peer_deaf_after_,
                       .peer_free_at = peer_free_at_,
                       .peer_frame_start = last_peer_start_,
                       .keys = keys()};
}

std::optional<CallEvent> CallControl::takeEvent() {
    if (events_.empty()) return std::nullopt;
    const CallEvent event = events_.front();
    events_.pop_front();
    return event;
}

}  // namespace ultra::session

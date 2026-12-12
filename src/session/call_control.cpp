#include "session/call_control.hpp"

#include <cstdint>
#include <optional>
#include <utility>
#include <variant>

#include "base/splitmix64.hpp"
#include "tx/control_tx.hpp"

namespace ultra::session {

namespace {

constexpr SampleTime kSamplesPerMs = 48;
constexpr std::uint64_t kBackoffSlots = 2;
// The airtime of a Connect or ConnectAck on the slowest modulation.
SampleTime connectSamples() {
    return tx::robustFrameSamples(
        Modulation::Fsk16, tx::controlCode(Modulation::Fsk16, wire::kLongContentBytes).air_bits);
}

std::uint16_t deafMs(SampleTime samples) {
    const SampleTime ms = (samples + kSamplesPerMs - 1) / kSamplesPerMs;
    return static_cast<std::uint16_t>(ms > 2550 ? 2550 : ms);
}

}  // namespace

CallControl::CallControl(const CallSettings& settings)
    : settings_(settings), me_(wire::hashCallsign(settings.me)), rng_(settings.seed) {}

void CallControl::takeCalls(bool on) {
    taking_calls_ = on;
}

Acceptance CallControl::acceptance() const {
    if (state_ == CallState::Idle)
        return taking_calls_ ? Acceptance::FirstContact : Acceptance::None;
    return Acceptance::FromPeer;
}

void CallControl::call(const wire::Callsign& peer) {
    if (state_ != CallState::Idle) return;
    state_ = CallState::Calling;
    peer_ = wire::hashCallsign(peer);
    // A new call takes a new seq, never the last one's: a late answer to it opens nothing.
    const auto previous = seq_;
    do {
        seq_ = static_cast<std::uint16_t>(splitmix64Next(rng_));
    } while (seq_ == previous);
    modulation_ = Modulation::Fsk16;
    attempt_ = 0;
    emit(CallEventKind::Calling);
    sendConnect(0);
}

void CallControl::hangUp() {
    if (state_ == CallState::Idle) return;
    jobs_.clear();  // a Connect or ConnectAck not yet taken is never keyed
    if (state_ == CallState::Connected) queue(JobKind::Disconnect, wire::Disconnect{}, 0);
    emit(CallEventKind::Disconnected);
    state_ = CallState::Idle;
    deadline_.reset();
}

void CallControl::sendConnect(SampleTime not_before) {
    wire::Connect connect{};
    connect.caller = settings_.me;
    connect.waveform_mask =
        1U << static_cast<unsigned>(Waveform::Fsk16) | 1U << static_cast<unsigned>(Waveform::Dpsk);
    connect.forced_rung = kNoRung;
    connect.deaf_after_ms = deafMs(settings_.deaf_after);
    ++attempt_;
    deadline_.reset();
    queue(JobKind::Connect, connect, not_before);
}

void CallControl::queue(JobKind kind, const wire::FrameBody& body, SampleTime not_before) {
    wire::ControlFrame frame{};
    frame.seq = seq_;
    frame.from = me_;
    frame.to = peer_;
    frame.body = body;
    tx::TxJob job;
    job.not_before = not_before;
    job.frames.push_back(tx::controlTxFrame(frame, modulation_));
    jobs_.emplace_back(kind, std::move(job));
}

void CallControl::heard(const Heard& heard) {
    const wire::ControlFrame& frame = heard.frame;
    if (frame.to != me_) return;
    if (std::holds_alternative<wire::Connect>(frame.body)) onConnect(heard);
    if (std::holds_alternative<wire::ConnectAck>(frame.body)) onConnectAck(heard);
    if (std::holds_alternative<wire::Disconnect>(frame.body) && frame.from == peer_ &&
        state_ != CallState::Idle) {
        emit(CallEventKind::Disconnected);
        state_ = CallState::Idle;
    }
}

void CallControl::onConnect(const Heard& heard) {
    const wire::ControlFrame& frame = heard.frame;
    const bool from_peer = frame.from == peer_;
    // The caller's retry of the call we answered: our ConnectAck was missed. The identical frame
    // again, after this copy; the state stays.
    if (from_peer && frame.seq == seq_ &&
        (state_ == CallState::Answered || state_ == CallState::Connected)) {
        queueAck(heard);
        return;
    }
    const bool idle_call = state_ == CallState::Idle && taking_calls_;
    // Both called each other: the lower hash answers, the higher waits for that answer.
    const bool crossed = state_ == CallState::Calling && from_peer && me_.value < peer_.value;
    // The peer called anew (it lost the session): a new call.
    const bool renewed = state_ != CallState::Idle && state_ != CallState::Calling && from_peer;
    if (!idle_call && !crossed && !renewed) return;
    state_ = CallState::Answered;
    peer_ = frame.from;
    seq_ = frame.seq;
    modulation_ = heard.modulation;
    deadline_.reset();
    queueAck(heard);
}

void CallControl::queueAck(const Heard& heard) {
    const auto& connect = std::get<wire::Connect>(heard.frame.body);
    const SampleTime length = tx::robustFrameSamples(
        heard.modulation, tx::controlCode(heard.modulation, wire::kLongContentBytes).air_bits);
    // The ConnectAck starts on the air no earlier than the caller hears again.
    const SampleTime not_before =
        heard.start + length + SampleTime{connect.deaf_after_ms} * kSamplesPerMs + kReplyGuard;
    wire::ConnectAck ack{};
    ack.answerer = settings_.me;
    ack.rung = kNoRung;
    ack.deaf_after_ms = deafMs(settings_.deaf_after);
    queue(JobKind::ConnectAck, ack, not_before);
}

void CallControl::onConnectAck(const Heard& heard) {
    if (state_ != CallState::Calling || heard.frame.from != peer_ || heard.frame.seq != seq_)
        return;
    state_ = CallState::Connected;
    deadline_.reset();
    emit(CallEventKind::Connected);
}

void CallControl::sent(const Sent& sent) {
    if (in_flight_.empty()) return;
    const JobKind kind = in_flight_.front();
    in_flight_.pop_front();
    if (kind == JobKind::Connect && state_ == CallState::Calling)
        deadline_ = sent.hears_again + kReplyGuard + settings_.reply_slack;
    if (kind == JobKind::ConnectAck && state_ == CallState::Answered) {
        state_ = CallState::Connected;
        emit(CallEventKind::Connected);
    }
}

void CallControl::advance(SampleTime decided_through) {
    if (state_ != CallState::Calling || !deadline_ || decided_through <= *deadline_) return;
    if (attempt_ >= settings_.attempts) {
        state_ = CallState::Idle;
        deadline_.reset();
        emit(CallEventKind::CallFailed);
        return;
    }
    // The identical Connect, in one of kBackoffSlots exchange-long slots.
    const auto slot = static_cast<SampleTime>(splitmix64Next(rng_) % kBackoffSlots);
    sendConnect(decided_through + slot * exchangeSamples());
}

SampleTime CallControl::exchangeSamples() const {
    return 2 * connectSamples() + 2 * settings_.deaf_after + kReplyGuard + settings_.reply_slack;
}

std::optional<tx::TxJob> CallControl::takeJob() {
    if (jobs_.empty()) return std::nullopt;
    auto [kind, job] = std::move(jobs_.front());
    jobs_.pop_front();
    in_flight_.push_back(kind);
    return std::move(job);
}

std::optional<CallEvent> CallControl::takeEvent() {
    if (events_.empty()) return std::nullopt;
    const CallEvent event = events_.front();
    events_.pop_front();
    return event;
}

void CallControl::emit(CallEventKind kind) {
    events_.push_back(CallEvent{kind, peer_});
}

}  // namespace ultra::session

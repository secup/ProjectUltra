// The job queue (what goes on it, its ends) and what an exchange publishes: its events, its setup.

#include <algorithm>
#include <cassert>
#include <initializer_list>
#include <optional>
#include <utility>
#include <variant>

#include "session/call_control.hpp"
#include "tx/control_tx.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::session {

// A rejected job can never report back to start a deadline. Preserve any earlier turn
// already promised to the peer, then fail the exchange without queuing a partial job.
void CallControl::encodingFailed() {
    leaveReplyTurn();
    endExchange();
    state_ = CallState::Idle;
    emit(CallEventKind::CallFailed);
}

bool CallControl::queue(ControlJob kind, std::initializer_list<wire::FrameBody> bodies,
                        SampleTime not_before, std::optional<wire::ControlCode> code,
                        sync::ChirpLength chirp) {
    tx::TxJob job;
    job.band = band_;
    job.not_before = not_before;
    job.chirp = chirp;
    // A short callee that never heard frame 3 identifies to every station.
    const wire::StationHash to = peer_ == wire::kNoStation ? wire::kEveryStation : peer_;
    bool names_me = false;
    for (const wire::FrameBody& body : bodies) {
        wire::ControlFrame frame{};
        frame.seq = seq_;
        frame.from = me_;
        frame.to = to;
        frame.body = body;
        auto encoded = tx::controlTxFrame(frame, tx::kControlModulation, code, callee_key_);
        assert(encoded.has_value());
        if (!encoded) {
            encodingFailed();
            return false;
        }
        job.frames.push_back(std::move(*encoded));
        names_me = names_me || std::holds_alternative<wire::Connect>(body) ||
                   std::holds_alternative<wire::ConnectAck>(body);
    }
    // A Connect or ConnectAck carries this station's callsign: a closing Ident still waiting is
    // not needed, and would push the answer past the caller's reply window.
    if (names_me)
        std::erase_if(jobs_,
                      [](const QueuedJob& q) { return q.teardown && q.kind == ControlJob::Ident; });
    jobs_.push_back(QueuedJob{kind, exchange_, std::move(job), code, to,
                              kind == ControlJob::Disconnect,
                              kind == ControlJob::Disconnect ? peer_callsign_ : std::nullopt});
    return true;
}

bool CallControl::identOwed() const {
    // A frame still to go that carries the callsign identifies the station: a Disconnect (its
    // Ident), a closing Ident, or a redial's Connect or ConnectAck.
    const bool queued = std::ranges::any_of(jobs_, [](const QueuedJob& q) {
        return q.teardown || q.kind == ControlJob::Connect || q.kind == ControlJob::ConnectAck;
    });
    return naming_.owed() && !queued && state_ != CallState::Calling;
}

// The Ident behind a Disconnect, alone.
QueuedJob CallControl::identBehind(const QueuedJob& disconnect, bool answerable) {
    QueuedJob ident = disconnect;
    ident.kind = ControlJob::Ident;
    ident.job.frames.erase(ident.job.frames.begin());
    ident.job.start_by = kNoLatest;
    ident.answerable = answerable;
    return ident;
}

// The closing Ident names the call it is owed for, whatever call was begun and cancelled since.
void CallControl::identifyAtEnd(SampleTime not_before, SampleTime start_by, bool in_place) {
    if (aborted_ || !identOwed()) return;
    if (!closing_ident_) {
        if (!queue(ControlJob::Ident, {ident()}, 0)) return;
        closing_ident_ = std::move(jobs_.back());
        jobs_.pop_back();
        closing_ident_->teardown = true;
        closing_ident_->peer = peer_callsign_;
        closing_ident_->answerable = peer_in_call_;
    }
    closing_ident_->job.start_by = std::min(closing_ident_->job.start_by, start_by);
    jobs_.push_back(*closing_ident_);
    jobs_.back().job.not_before = not_before;
    jobs_.back().lone = !in_place && start_by == kNoLatest;
}

void CallControl::giveUp(CallFailure why) {
    if (state_ != CallState::Calling) return;
    leaveReplyTurn();
    endExchange();
    state_ = CallState::Idle;
    emit(CallEventKind::CallFailed);
    events_.back().failure = why;
    identifyAtEnd(0);
}

void CallControl::putIdentBack() {
    if (!jobs_.empty() && jobs_.front().lone) jobs_.pop_front();
}

void CallControl::abort() {
    const bool in_call = state_ != CallState::Idle;
    const bool connected =
        state_ == CallState::Connected || state_ == CallState::Answered || by_burst_;
    const auto left = std::ranges::find(jobs_, ControlJob::Disconnect, &QueuedJob::kind);
    if (left != jobs_.end()) closing_ident_ = identBehind(*left, true);
    jobs_.clear();
    aborted_ = true;
    takeCalls(Answering::Off);
    if (!in_call) return;
    // The peer may still answer what it heard: a redial waits until it hears again.
    holdJobsUntil(std::max(peer_free_at_, turns_.fence().value_or(0)));
    leaveReplyTurn();
    endExchange();
    state_ = CallState::Idle;
    peer_in_call_ = connected;
    emit(CallEventKind::Disconnected);
}

void CallControl::sendOwedIdent() {
    if (!owesIdent()) return;
    aborted_ = false;
    if (closing_ident_) closing_ident_->job.start_by = kNoLatest;
    identifyAtEnd(0);
}

std::optional<bool> CallControl::identSettled() const {
    const auto ident = [](const auto& job) { return job.kind == ControlJob::Ident; };
    if (std::ranges::any_of(jobs_, ident) || std::ranges::any_of(taken_, ident))
        return std::nullopt;
    return naming_.owed();
}

bool CallControl::closingWork() const {
    return naming_.owed() ||
           std::ranges::any_of(jobs_, [](const QueuedJob& q) { return !q.teardown; });
}

std::optional<SampleTime> CallControl::nextJobAt() const {
    if (jobs_.empty()) return std::nullopt;
    return std::max(jobs_.front().job.not_before, airFreeAt());
}

std::optional<ControlJobInfo> CallControl::nextJob() const {
    if (jobs_.empty()) return std::nullopt;
    const QueuedJob& next = jobs_.front();
    return ControlJobInfo{next.kind, next.to, next.code, airUseOf(next)};
}

AirUse CallControl::airUseOf(const QueuedJob& job) const {
    if (job.kind == ControlJob::Ident) return job.lone ? AirUse::Opens : AirUse::Expected;
    if (job.kind != ControlJob::Connect && job.kind != ControlJob::CallSignature)
        return AirUse::Expected;
    return attempt_ + short_attempt_ == 1 ? AirUse::Opens : AirUse::Repeats;
}

std::optional<tx::TxJob> CallControl::takeJob() {
    const auto due = nextJobAt();
    if (!due) return std::nullopt;
    QueuedJob queued = std::move(jobs_.front());
    queued.job.not_before = *due;
    jobs_.pop_front();
    aborted_ = false;
    // A Disconnect's report may ask for its Ident again; anything else keyed is another call's.
    if (queued.kind == ControlJob::Disconnect)
        closing_ident_ = identBehind(queued, true);
    else if (!queued.teardown)
        closing_ident_.reset();
    taken_.push_back(TakenJob{.kind = queued.kind,
                              .exchange = queued.exchange,
                              .peer = queued.peer,
                              .band = queued.job.band,
                              .clear_at = queued.clear_at,
                              .answerable = queued.answerable});
    // Taken is on the air: the caller may key DATA as soon as it ends.
    const bool answer =
        queued.kind == ControlJob::ConnectAck || queued.kind == ControlJob::ShortConnectAck;
    if (answer && queued.exchange == exchange_) publishSetup(DataRole::Receiver, accepted_bytes_);
    if (queued.word && queued.exchange == exchange_) turnTaken(*queued.word);
    return std::move(queued.job);
}

std::optional<std::uint32_t> CallControl::setupGeneration() const {
    if (!setup_published_ || state_ == CallState::Idle) return std::nullopt;
    return generation_;
}

void CallControl::publishSetup(DataRole role, std::uint16_t payload_bytes) {
    if (setup_published_) return;  // a repeated answer, same call
    setup_published_ = true;
    naming_.callUp(peer_free_at_);
    turns_ = TurnKeeper(role);
    setup_ = DataSetup{.role = role,
                       .peer = peer_,
                       .seq = seq_,
                       .generation = ++generation_,
                       .band = band_,
                       .first_rung = first_rung_,
                       .deaf_after = announced_,
                       .peer_deaf_after = peer_deaf_after_,
                       .peer_free_at = peer_free_at_,
                       .peer_frame_start = last_peer_start_,
                       .peer_snr_db = last_peer_snr_db_,
                       .keys = keys(),
                       .callsign_item = callsign_item_,
                       .payload_bytes = payload_bytes,
                       .first_chirp = first_chirp_,
                       .by_burst = by_burst_,
                       .continued = continued_};
}

std::optional<DataSetup> CallControl::takeSetup() {
    std::optional<DataSetup> setup = setup_;
    setup_.reset();
    return setup;
}

bool CallControl::identifyCaller(std::uint32_t generation, const wire::Callsign& caller) {
    if (!callsign_item_ || short_ != ShortStep::Accepting || setupGeneration() != generation)
        return false;
    if (wire::hashCallsign(caller) != peer_ || (peer_callsign_ && *peer_callsign_ != caller))
        return false;
    identify(caller);
    return true;
}

// A peer proved its callsign: counted once per exchange, including repeated DATA.
void CallControl::identify(const wire::Callsign& peer) {
    peer_callsign_ = peer;
    if (identified_) return;
    identified_ = true;
    ++identifications_;
}

void CallControl::emit(CallEventKind kind) {
    events_.push_back(
        CallEvent{kind, peer_, seq_, first_rung_, setup_code_, by_burst_, std::nullopt, dial_});
}

std::optional<CallEvent> CallControl::takeEvent() {
    if (events_.empty()) return std::nullopt;
    const CallEvent event = events_.front();
    events_.pop_front();
    return event;
}

void CallControl::retimeDisconnect(SampleTime not_before) {
    const auto left = std::ranges::find(jobs_, true, &QueuedJob::teardown);
    if (left != jobs_.end()) left->job.not_before = not_before;
}

void CallControl::answerWithDisconnect(SampleTime not_before, const TurnKeeper& turns) {
    const auto left = std::ranges::find(jobs_, ControlJob::Disconnect, &QueuedJob::kind);
    if (left == jobs_.end()) return;
    holds_.grantedBy(left->to, not_before);
    left->job.not_before = not_before;
    left->job.start_by = turns.replyBy();
    left->clear_at = turns.grantsOver(longFrameSamples(left->job.band));
}

void CallControl::onDisconnect(const Heard& heard) {
    const wire::ControlFrame& frame = heard.frame;
    if (state_ == CallState::Idle || frame.from != peer_ || frame.seq != seq_) return;
    // It takes no turn it was granted, a Grant still on the air included.
    holds_.grantOver();
    for (TakenJob& job : taken_)
        job.grant.reset();
    endExchange();
    emit(CallEventKind::Disconnected);
    state_ = CallState::Idle;
    // The closer's Ident follows its Disconnect on the same key-down: this station's waits until
    // the closer hears again after it.
    holdJobsUntil(peerFreeAfter(disconnectKeyDownEnd(heard.band, heard.start + heard.samples)));
    identifyAtEnd(0, kNoLatest, true);
}

bool CallControl::disconnectQueued() const {
    return std::ranges::find(jobs_, ControlJob::Disconnect, &QueuedJob::kind) != jobs_.end();
}

void CallControl::sendDisconnectEarly(SampleTime not_before) {
    const auto held = std::ranges::find(jobs_, ControlJob::Disconnect, &QueuedJob::kind);
    if (held == jobs_.end()) return;
    QueuedJob now = *held;
    now.job.not_before = not_before;
    jobs_.push_front(std::move(now));
}

void CallControl::dropDisconnect(bool peer_ended, SampleTime start_by) {
    if (peer_ended) holds_.grantOver();
    const auto left = std::ranges::find(jobs_, ControlJob::Disconnect, &QueuedJob::kind);
    if (left == jobs_.end()) return;
    closing_ident_ = identBehind(*left, !peer_ended);
    closing_ident_->job.start_by = start_by;
    jobs_.erase(left);
    identifyAtEnd(0, start_by, peer_ended);
}

}  // namespace ultra::session

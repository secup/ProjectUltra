// The job queue's ends and what an exchange publishes: its jobs, its events, its setup.

#include <optional>
#include <utility>

#include "session/call_control.hpp"

namespace ultra::session {

std::optional<ControlJobInfo> CallControl::nextJob() const {
    if (jobs_.empty()) return std::nullopt;
    const Queued& next = jobs_.front();
    return ControlJobInfo{next.kind, next.to, next.code};
}

std::optional<tx::TxJob> CallControl::takeJob() {
    if (jobs_.empty()) return std::nullopt;
    Queued queued = std::move(jobs_.front());
    jobs_.pop_front();
    taken_.push_back(Taken{queued.kind, queued.exchange});
    // Taken is on the air: the caller may key DATA as soon as it ends.
    const bool answer =
        queued.kind == ControlJob::ConnectAck || queued.kind == ControlJob::ShortConnectAck;
    if (answer && queued.exchange == exchange_) publishSetup(CallRole::Answerer);
    return std::move(queued.job);
}

std::optional<std::uint32_t> CallControl::setupGeneration() const {
    if (!setup_published_ || state_ == CallState::Idle) return std::nullopt;
    return exchange_;
}

std::optional<DataSetup> CallControl::takeSetup() {
    std::optional<DataSetup> setup = setup_;
    setup_.reset();
    return setup;
}

// A peer proved its callsign: counted once per exchange (a re-keyed Ident adds nothing).
void CallControl::identify() {
    if (identified_) return;
    identified_ = true;
    ++identifications_;
}

void CallControl::emit(CallEventKind kind) {
    events_.push_back(CallEvent{kind, peer_, seq_, first_rung_, setup_code_});
}

}  // namespace ultra::session

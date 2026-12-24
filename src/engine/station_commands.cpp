// The frontend's commands, queued for the control thread (StationCore's interface).

#include <atomic>
#include <cassert>
#include <utility>

#include "engine/station_impl.hpp"

namespace ultra::engine {

bool StationCore::Impl::command(Command given) {
    const bool queued = commands.tryPush(std::move(given));
    if (queued) commands_sent.fetch_add(1, std::memory_order_release);
    wakeControl();
    return queued;
}

bool StationCore::call(const wire::Callsign& to, std::uint32_t dial, bool keep_open) {
    assert(dial != 0);
    return impl_->command(
        {.kind = Command::Kind::Call, .to = to, .dial = dial, .keep_open = keep_open});
}

bool StationCore::hangUp() {
    return impl_->command({.kind = Command::Kind::HangUp});
}

bool StationCore::takeCalls(session::Answering answering) {
    return impl_->command({.kind = Command::Kind::TakeCalls, .answering = answering});
}

bool StationCore::acceptCall(const wire::Callsign& caller, std::uint16_t seq, Band band) {
    return impl_->command(
        {.kind = Command::Kind::AcceptCall, .to = caller, .seq = seq, .band = band});
}

bool StationCore::refuseCall(const wire::Callsign& caller, std::uint16_t seq, Band band) {
    return impl_->command(
        {.kind = Command::Kind::RefuseCall, .to = caller, .seq = seq, .band = band});
}

}  // namespace ultra::engine

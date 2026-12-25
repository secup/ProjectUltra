// The frontend's commands: queued for the control thread (StationCore's interface), and carried
// out by it.

#include <algorithm>
#include <atomic>
#include <cassert>
#include <utility>

#include "base/sample_time.hpp"
#include "engine/station_impl.hpp"

namespace ultra::engine {

bool StationCore::Impl::command(Command given) {
    const bool queued = commands.tryPush(std::move(given));
    if (queued) commands_sent.fetch_add(1, std::memory_order_release);
    wakeControl();
    return queued;
}

// The owed Ident a frontend asked for, or one the frequency was in use for, once it can key at once
// and nothing is heard (a frame, where the station does not listen first): until then it stays a
// wish, which runs out and which a stop takes back. What is owed is known once every key-down's
// report is read: one cut short may be what owes it.
void StationCore::Impl::keyWishedIdent(SampleTime take_until) {
    if (!ident_wished_until) return;
    if (step_from > *ident_wished_until || (keyed.empty() && !calls->owesIdent())) {
        ident_wished_until.reset();
    } else if (!closing && mayKey(take_until) &&
               keysNow(std::max(calls->airFreeAt(), turn_held_until), take_until) &&
               (sense ? watch.free(session::AirUse::Opens, step_from) : !receiving)) {
        ident_wished_until.reset();
        calls->sendOwedIdent();
    }
}

// The frontend's word on the Ident it asked for, once nothing of it is pending.
void StationCore::Impl::tellIdentSettled(SampleTime at) {
    if (!ident_asked || ident_wished_until || !keyed.empty()) return;
    const std::optional<bool> owed = calls->identSettled();
    if (!owed) return;
    ident_asked = false;
    StationEvent event{};
    event.kind = StationEventKind::IdentSettled;
    event.at = at;
    event.ident_owed = *owed;
    emit(event);
}

// The operator's commands, in their order.
void StationCore::Impl::takeCommands() {
    Command command;
    while (commands.tryPop(command)) {
        switch (command.kind) {
            case Command::Kind::Call:
                dial(command.to, command.dial, command.keep_open);
                break;
            case Command::Kind::QueueItem:
                appendItem(command.to, std::move(command.file));
                break;
            case Command::Kind::DropItems:
                dropQueued(command.to);
                break;
            case Command::Kind::HangUp:
                hangUpCall(true);
                break;
            case Command::Kind::Abort:
                abortCall(command.cut);
                break;
            case Command::Kind::CallAnyway:
                call_anyway = calls->state() == session::CallState::Calling;
                break;
            case Command::Kind::FrequencyChanged:
                watch.note({}, receiving);
                break;
            case Command::Kind::SendOwedIdent:
                ident_wished_until = step_from + kIdentWish;
                ident_asked = true;
                break;
            case Command::Kind::TakeCalls:
                calls->takeCalls(command.answering);
                break;
            case Command::Kind::AcceptCall:
                calls->acceptCall(command.to, command.seq, command.band);
                break;
            case Command::Kind::RefuseCall:
                calls->refuseCall(command.to, command.seq, command.band);
                break;
            case Command::Kind::SendFile:
                pending_file = std::move(command.file);
                break;
        }
    }
}

bool StationCore::call(const wire::Callsign& to, std::uint32_t dial, bool keep_open) {
    assert(dial != 0);
    return impl_->command(
        {.kind = Command::Kind::Call, .to = to, .dial = dial, .keep_open = keep_open});
}

bool StationCore::hangUp() {
    return impl_->command({.kind = Command::Kind::HangUp});
}

// Off the air by the card's next period, however far behind the control thread is. The command's
// place in the queue parts what was asked before it, which goes, from what is asked after it.
bool StationCore::abort() {
    if (impl_->commands.size() == impl_->commands.capacity()) return false;
    return impl_->command({.kind = Command::Kind::Abort, .cut = impl_->playout.cut()});
}

bool StationCore::sendOwedIdent() {
    return impl_->command({.kind = Command::Kind::SendOwedIdent});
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

// A dial owns its prepared items until setup is installed or abandoned (engine.md, The data path).
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <iterator>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "engine/station_impl.hpp"
#include "link/file_stream.hpp"
#include "link/queued_content.hpp"
#include "session/call_control.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

bool StationCore::sendFile(std::vector<std::uint8_t> file) {
    auto stream = link::encodeFile(file);
    if (!stream) return false;
    return impl_->command(Command{Command::Kind::SendFile, {}, std::move(*stream)});
}

bool StationCore::queueItem(const wire::Callsign& to, const link::ItemMetadata& metadata,
                            std::span<const std::uint8_t> bytes) {
    if (wire::hashCallsign(to) == impl_->me) return false;
    auto stream = link::encodeItem(metadata, bytes);
    if (!stream) return false;
    return impl_->command(Command{Command::Kind::QueueItem, to, std::move(*stream)});
}

bool StationCore::dropItems(const wire::Callsign& to) {
    return impl_->command(Command{Command::Kind::DropItems, to, {}});
}

bool StationCore::takeItem(ReceivedItem& item) {
    std::optional<ReceivedItem> oldest = impl_->received.take();
    if (oldest) item = std::move(*oldest);
    return oldest.has_value();
}

bool StationCore::takeConstellation(MemberPoints& points) {
    const MemberPoints* newest = impl_->constellation.take();
    if (newest != nullptr) points = *newest;
    return newest != nullptr;
}

bool StationCore::takeFile(std::vector<std::uint8_t>& file) {
    ReceivedItem item;
    if (!takeItem(item)) return false;
    file = std::move(item.content.bytes);
    return true;
}

void StationCore::Impl::appendItem(const wire::Callsign& to, link::FileStream file) {
    auto queue = std::ranges::find(queues, to, &PeerQueue::peer);
    if (queue == queues.end()) {
        queues.push_back({.peer = to, .items = {}});
        queue = std::prev(queues.end());
    }
    const bool added = queue->items.push(std::move(file));
    assert(added);  // frontend only submits whole, individually encodable items
    (void)added;
}

// While Calling, the dial holds its batch as a count of the queue's first items until its sender
// takes them. In any other state no dial will send them, even one abandoned in this same step.
void StationCore::Impl::dropQueued(const wire::Callsign& to) {
    StationEvent event{};
    event.kind = StationEventKind::ItemsDropped;
    event.at = step_from;
    event.peer = wire::hashCallsign(to);
    const auto queue = std::ranges::find(queues, to, &PeerQueue::peer);
    if (queue != queues.end()) {
        const bool announced = calls->state() == session::CallState::Calling && dialled &&
                               dialled->peer == to && !dialled->batch;
        event.items = static_cast<std::uint32_t>(queue->items.keep(announced ? dialled->items : 0));
        if (queue->items.empty()) queues.erase(queue);
    }
    emit(event);
}

void StationCore::Impl::dial(const wire::Callsign& to, std::uint32_t number, bool keep_open) {
    if (calls->state() != session::CallState::Idle) {
        StationEvent event{};
        event.kind = StationEventKind::CallFailed;
        event.at = step_from;
        event.peer = wire::hashCallsign(to);
        event.dial = number;
        emit(event);
        return;
    }
    // Idle: an earlier dial, if any, was abandoned (a hang-up in this same step). What it never
    // sent stays queued for its callsign alone, never this one's.
    abandonDial(step_from);
    call_anyway = false;
    watch.callBegins();
    if (wire::hashCallsign(to) == me) {
        calls->call(to, 0,
                    number);  // session reports the rejected dial, without touching the queue
        return;
    }
    if (pending_file) {
        appendItem(to, std::move(*pending_file));
        pending_file.reset();
    }
    const auto queue = std::ranges::find(queues, to, &PeerQueue::peer);
    if (queue == queues.end()) {
        calls->call(to, 0, number, keep_open);
        return;
    }
    if (!calls->call(to, queue->items.plannedBytes(), number, keep_open,
                     continuing.offer(to, queue->items)))
        return;
    dialled = Dialled{.peer = to, .items = queue->items.plannedItems(), .number = number};
}

}  // namespace ultra::engine

// A dial owns its prepared items until setup is installed or abandoned (engine.md, The data path).
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <iterator>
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

bool StationCore::takeItem(ReceivedItem& item) {
    return impl_->files_out.tryPop(item);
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

void StationCore::Impl::dial(const wire::Callsign& to) {
    if (calls->state() != session::CallState::Idle) return;
    // Idle: an earlier dial, if any, was abandoned (a hang-up in this same step). What it never
    // sent stays queued for its callsign alone, never this one's.
    abandonDial(step_from);
    if (wire::hashCallsign(to) == me) {
        calls->call(to);  // session reports the rejected dial, without touching the queue
        return;
    }
    if (pending_file) {
        appendItem(to, std::move(*pending_file));
        pending_file.reset();
    }
    const auto queue = std::ranges::find(queues, to, &PeerQueue::peer);
    if (queue == queues.end()) {
        calls->call(to);
        return;
    }
    if (!calls->call(to, queue->items.plannedBytes())) return;
    dialled = Dialled{.peer = to, .items = queue->items.plannedItems()};
}

}  // namespace ultra::engine

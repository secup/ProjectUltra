#include "app/outbox.hpp"

#include <algorithm>
#include <iterator>
#include <optional>
#include <utility>

#include "link/file_stream.hpp"
#include "link/queued_content.hpp"

namespace ultra::app {

namespace {

constexpr const char* kBusy = "the station is busy: try again";

}  // namespace

// The core goes by the address on the air, a hash of the callsign.
std::string Outbox::refusalOf(const std::string& peer) const {
    const std::optional<wire::Callsign> to = wire::makeCallsign(peer);
    if (!to) return "\"" + peer + "\" is not a valid callsign";
    if (!own_ || wire::hashCallsign(*to) != wire::hashCallsign(*own_)) return {};
    return *to == *own_ ? "that is this station's own callsign"
                        : "that callsign has this station's own address on the air";
}

// Whether an entry can be encoded is settled here, once: its content never changes.
bool Outbox::queue(const wire::Callsign& to, LogEntry entry, std::string& error) {
    entry.peer = callsignText(to);
    error = refusalOf(entry.peer);
    if (!error.empty()) return false;
    const std::optional<link::FileStream> encoded = link::encodeItem(entry.content, entry.bytes);
    if (!encoded) {
        error = "it is too large to send";
        return false;
    }
    entry.stream_bytes = encoded->bytes.size();
    log_.add(std::move(entry));
    return true;
}

bool Outbox::sendAgain(std::uint64_t id, std::string& error) {
    const LogEntry* const sent = log_.find(id);
    if (sent == nullptr || sent->direction != Direction::Sent || !isFinished(*sent)) {
        error = "only what was sent, or failed to be, can be sent again";
        return false;
    }
    error = refusalOf(sent->peer);
    if (!error.empty()) return false;
    LogEntry again;
    again.peer = sent->peer;
    again.content = sent->content;
    again.bytes = sent->bytes;
    again.stream_bytes = sent->stream_bytes;
    log_.add(std::move(again));
    return true;
}

bool Outbox::remove(std::span<const std::uint64_t> ids, engine::StationCore* core,
                    std::string& error) {
    std::set<std::string> peers;
    for (const std::uint64_t id : ids) {
        const LogEntry* const entry = log_.find(id);
        if (entry == nullptr || isFinished(*entry) || deleted_.contains(id)) continue;
        if (underWay(*entry)) {
            error = ids.size() == 1 ? "the call under way carries it: hang up first"
                                    : "the call under way carries some of these: hang up first";
            return false;
        }
        if (holds(*entry)) peers.insert(entry->peer);
    }
    for (const std::string& peer : peers) {
        const std::optional<wire::Callsign> to = wire::makeCallsign(peer);
        if (!to || core == nullptr || !core->dropItems(*to)) {
            error = kBusy;
            return false;
        }
        drops_.push_back({.peer = peer, .covers = held_[peer].size()});
    }
    for (const std::uint64_t id : ids) {
        const LogEntry* const entry = log_.find(id);
        if (entry == nullptr) continue;
        if (holds(*entry))
            deleted_.insert(id);
        else
            log_.remove(id);
    }
    return true;
}

bool Outbox::removeQueued(const std::string& peer, engine::StationCore* core, std::string& error) {
    const Ids ids = waiting(peer);
    const auto stay = std::ranges::count_if(log_.entries(), [&](const LogEntry& entry) {
        return (peer.empty() || entry.peer == peer) && underWay(entry);
    });
    if (ids.empty()) {
        error =
            stay == 0 ? "nothing is queued" : "the call under way carries it all: hang up first";
        return false;
    }
    if (!remove(ids, core, error)) return false;
    std::string done = std::to_string(ids.size()) + " queued deleted";
    if (stay != 0)
        done += ", " + std::to_string(stay) + " kept for the call under way: hang up first";
    calls_.notice(done);
    return true;
}

bool Outbox::underWay(const LogEntry& entry) const {
    return entry.progress == Progress::Sending ||
           (entry.progress == Progress::Queued && calls_.carries(entry.id));
}

Outbox::Ids Outbox::waiting(const std::string& peer) const {
    Ids ids;
    for (const std::uint64_t id : log_.queued(peer))
        if (!deleted_.contains(id) && !calls_.carries(id)) ids.push_back(id);
    return ids;
}

Outbox::Ids Outbox::nextBatch(const std::string& peer) const {
    Ids batch;
    link::BatchRoom room;
    for (const std::uint64_t id : waiting(peer)) {
        const LogEntry& entry = log_.entry(id);
        if (!room.take(entry.stream_bytes, entry.bytes.size())) break;
        batch.push_back(id);
    }
    return batch;
}

bool Outbox::holds(const LogEntry& entry) const {
    const auto held = held_.find(entry.peer);
    return held != held_.end() && std::ranges::find(held->second, entry.id) != held->second.end();
}

bool Outbox::leaving(const LogEntry& entry) const {
    const auto held = held_.find(entry.peer);
    if (held == held_.end()) return false;
    const auto place = static_cast<std::size_t>(
        std::distance(held->second.begin(), std::ranges::find(held->second, entry.id)));
    return std::ranges::any_of(
        drops_, [&](const Drop& drop) { return drop.peer == entry.peer && place < drop.covers; });
}

// An entry that goes with a drop though nobody deleted it is given anew once it is out, and what
// was queued behind it waits, so that the order stays.
void Outbox::hand(engine::StationCore& core) {
    std::set<std::string> waits;
    for (const std::uint64_t id : log_.queued()) {
        const LogEntry& entry = log_.entry(id);
        if (deleted_.contains(id) || waits.contains(entry.peer)) continue;
        if (holds(entry)) {
            if (leaving(entry)) waits.insert(entry.peer);
            continue;
        }
        if (const std::string refused = refusalOf(entry.peer); !refused.empty()) {
            calls_.notice("not sent to " + entry.peer + ": " + refused);
            log_.progress(id, Progress::Failed, refused);
            continue;
        }
        const std::optional<wire::Callsign> to = wire::makeCallsign(entry.peer);
        // Refused now, it is for a full command queue: a later look finds room.
        if (!to || !core.queueItem(*to, entry.content, entry.bytes)) return;
        held_[entry.peer].push_back(id);
    }
}

bool Outbox::handed(const std::string& peer) const {
    return std::ranges::all_of(waiting(peer), [this](std::uint64_t id) {
        const LogEntry& entry = log_.entry(id);
        return holds(entry) && !leaving(entry);
    });
}

std::size_t Outbox::batchBytes(const std::string& peer) const {
    std::size_t bytes = 0;
    for (const std::uint64_t id : nextBatch(peer))
        bytes += log_.entry(id).stream_bytes;
    return bytes;
}

// The event names the station by its address alone, which the queue it was taken from resolves even
// where no callsign has been shown yet.
std::string Outbox::queueOf(const engine::StationEvent& event) const {
    std::string peer = calls_.stationOf(event);
    if (!peer.empty()) return peer;
    for (const auto& [name, ids] : held_) {
        const std::optional<wire::Callsign> callsign = wire::makeCallsign(name);
        if (!ids.empty() && callsign && wire::hashCallsign(*callsign) == event.peer) return name;
    }
    return peer;
}

Outbox::Ids Outbox::taken(const engine::StationEvent& event) {
    const std::string peer = queueOf(event);
    std::deque<std::uint64_t>& held = held_[peer];
    const auto count = static_cast<std::ptrdiff_t>(std::min<std::size_t>(event.items, held.size()));
    const Ids ids(held.begin(), held.begin() + count);
    held.erase(held.begin(), held.begin() + count);
    for (Drop& drop : drops_)
        if (drop.peer == peer) drop.covers -= std::min(drop.covers, ids.size());
    const auto late =
        std::ranges::count_if(ids, [this](std::uint64_t id) { return deleted_.erase(id) != 0; });
    if (late != 0)
        calls_.notice(std::to_string(late) +
                      " deleted too late: the call had already taken it, and it is being sent");
    return ids;
}

void Outbox::dropped(std::size_t items) {
    if (drops_.empty()) return;
    const Drop done = std::move(drops_.front());
    drops_.pop_front();
    std::deque<std::uint64_t>& held = held_[done.peer];
    const std::size_t count = std::min(items, done.covers);
    const auto end = held.begin() + static_cast<std::ptrdiff_t>(done.covers);
    const auto begin = end - static_cast<std::ptrdiff_t>(count);
    for (auto id = begin; id != end; ++id)
        if (deleted_.erase(*id) != 0) log_.remove(*id);
    held.erase(begin, end);
    for (Drop& drop : drops_)
        if (drop.peer == done.peer) drop.covers -= std::min(drop.covers, count);
}

void Outbox::stationGone() {
    for (const std::uint64_t id : deleted_)
        log_.remove(id);
    deleted_.clear();
    drops_.clear();
    held_.clear();
}

}  // namespace ultra::app

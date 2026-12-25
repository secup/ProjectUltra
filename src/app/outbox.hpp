#pragma once

// What the operator queued, and how much of it the core holds (docs/design/app.md, The outbox).
// The core takes and drops items by its own steps, a moment behind this side: an entry leaves the
// core's queue here only on the core's word, so a deleted one is never sent unnoticed and no other
// is sent twice.

#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <vector>

#include "app/call_tracker.hpp"
#include "app/contact_log.hpp"
#include "engine/station_core.hpp"
#include "wire/station.hpp"

namespace ultra::app {

// Why a command is refused when the core has no room for it.
inline constexpr const char* kStationBusy = "the station is busy: try again";

class Outbox {
   public:
    using Ids = std::vector<std::uint64_t>;

    Outbox(ContactLog& log, CallTracker& calls) : log_(log), calls_(calls) {}

    // The station's own callsign, as its settings have it: nothing goes to that one.
    void setOwn(const std::string& callsign) { own_ = wire::makeCallsign(callsign); }
    // Why no call can ever carry anything to `peer`, in plain words; empty when one may.
    std::string refusalOf(const std::string& peer) const;

    // Every command: false, and `error` in plain words, when it is refused. `core`: the station's
    // while it runs, else null.
    bool queue(const wire::Callsign& to, LogEntry entry, std::string& error);
    bool sendAgain(std::uint64_t id, std::string& error);
    // A deleted entry the core holds stays in the log until the core has dropped it.
    bool remove(std::span<const std::uint64_t> ids, engine::StationCore* core, std::string& error);
    // Every station's queue, or `peer`'s alone.
    bool removeQueued(const std::string& peer, engine::StationCore* core, std::string& error);

    // Whether a call under way has `entry` still to deliver, or is about to take it.
    bool underWay(const LogEntry& entry) const;
    // `peer`'s queued entries that no call has a hold on, in order.
    Ids waiting(const std::string& peer) const;
    // Those of them its next call takes: as many as one call's stream holds.
    Ids nextBatch(const std::string& peer) const;
    // What those take of its stream.
    std::size_t batchBytes(const std::string& peer) const;

    // Gives the core what it does not hold yet, in the log's order, as far as it has room. An entry
    // it can never take fails, with the reason, and does not hold up the others.
    void hand(engine::StationCore& core);
    // Whether the core holds all that waits for `peer`.
    bool handed(const std::string& peer) const;
    // The core's sender took the first items it held for a station (ItemsTaken): which they were.
    Ids taken(const engine::StationEvent& event);
    // The core carried out the oldest drop not yet heard of; `items` went.
    void dropped(std::size_t items);
    // The core is no more, and what it held with it.
    void stationGone();

   private:
    // A drop the core has not answered: the first `covers` it holds for `peer` were there then.
    struct Drop {
        std::string peer;
        std::size_t covers = 0;
    };

    bool holds(const LogEntry& entry) const;
    bool leaving(const LogEntry& entry) const;
    std::string queueOf(const engine::StationEvent& event) const;

    ContactLog& log_;
    CallTracker& calls_;
    std::optional<wire::Callsign> own_;
    std::map<std::string, std::deque<std::uint64_t>> held_;  // the core's queues, by station
    std::deque<Drop> drops_;
    std::set<std::uint64_t> deleted_;  // by the operator, and the core has yet to drop them
};

}  // namespace ultra::app

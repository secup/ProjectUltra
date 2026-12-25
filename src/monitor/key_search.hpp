#pragma once

// Keys of calls whose opening was not read (docs/design/monitor.md, Without frame 3 or 4). What
// either search finds is a candidate: DATA proves it.

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <vector>

#include "monitor/key_ring.hpp"
#include "monitor/names.hpp"
#include "wire/station.hpp"

namespace ultra::monitor {

struct FoundCall {
    CallId call;
    std::uint32_t callee_key;
};

// A call heard from its middle, its callee remembered: its seq is all that is unknown, so a DATA
// block that no key opens is looked up among the keys of every seq. One block fits some seq by
// chance at 2^-16 a callsign, so a seq counts when two blocks fit it.
class SeqSearch {
   public:
    // The calls from `from` to each of `callees`; the same pair again changes nothing.
    void listen(wire::StationHash from, wire::StationHash to, std::span<const Names::Name> callees);
    std::optional<FoundCall> fit(std::uint32_t data_key);

   private:
    struct Entry {
        std::uint32_t data_key;
        std::uint32_t callee_key;
        std::uint16_t seq;
    };

    wire::StationHash from_ = wire::kNoStation;
    wire::StationHash to_ = wire::kNoStation;
    std::vector<Entry> entries_;  // by data_key
    std::vector<Entry> fitted_;
};

// One direction's pair key known, the other's by trying every callee key: about one false one comes
// with the right one. Spread over the stream's steps, so that a listener keeps up with the air.
class CalleeSearch {
   public:
    // 2^32 keys in 2,048 steps of 21 ms: 44 s of air, 1 ms of one M4 core a step.
    static constexpr std::uint64_t kKeysPerStep = std::uint64_t{1} << 21;
    // Paths waiting, and paths done that are not tried again: every one KeyRing can hold, twice.
    static constexpr std::size_t kMaxPaths = 2 * KeyRing::kMaxKeys;

    // Queues a path not tried yet; the latest offered goes first.
    void offer(const PathKey& known);
    bool busy() const { return !waiting_.empty(); }
    // The next step's keys: those that give the path's pair key.
    std::vector<FoundCall> step();

   private:
    struct Path {
        PathKey known;
        std::uint64_t next = 0;
    };

    std::vector<Path> waiting_;  // the last is searched
    std::deque<std::uint32_t> tried_;
};

}  // namespace ultra::monitor

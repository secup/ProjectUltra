#pragma once

// The checksum keys of the calls a listener hears (docs/design/monitor.md, How a call opens). A
// call request read without its key only shows a candidate; the first DATA frame whose CRC passes
// under a candidate proves it. Several candidates of one call are held side by side, since a retry
// or the answer may show another.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::monitor {

struct CallId {
    wire::StationHash caller;
    wire::StationHash callee;
    std::uint16_t seq;
    friend bool operator==(const CallId&, const CallId&) = default;
};

// What a call request announces of the caller's first stream and of its radio.
struct Opening {
    std::uint16_t payload_bytes = 0;
    bool callsign_item = false;  // the stream begins with the caller's callsign
    SampleTime deaf_after = 0;
};

// One direction of a call under one pair key.
struct PathKey {
    CallId call;
    bool from_caller;
    std::uint32_t pair;
    bool proven = false;
    std::optional<Opening> opening{};  // only a caller's

    wire::StationHash from() const { return from_caller ? call.caller : call.callee; }
    wire::StationHash to() const { return from_caller ? call.callee : call.caller; }
    std::uint32_t dataKey() const;
    std::uint32_t ackKey() const;
};

class KeyRing {
   public:
    // Four calls (the ends of two, twice over) with both directions under three candidates each.
    // Every key held costs each DATA check another 2^-32 of a false pass.
    static constexpr std::size_t kMaxKeys = 24;

    // The keys a decoded control frame shows, its block's own `key` (wire::keyOfBlock); true when
    // one was new.
    bool learn(const wire::ControlFrame& frame, std::uint32_t key);

    // The key a DATA block, or a control frame of this sender and receiver, was sealed with.
    std::optional<PathKey> ofData(std::uint32_t key) const;
    std::optional<PathKey> ofControl(const wire::ControlFrame& frame, std::uint32_t key) const;
    std::optional<PathKey> ofAck(std::span<const std::uint8_t> block) const;
    // Every key a tone ACK from `from` to `to` may be sealed under.
    std::vector<PathKey> ofPath(wire::StationHash from, wire::StationHash to) const;
    // A DATA frame passed under this key: that direction's other candidates go.
    void prove(const PathKey& key);

    std::vector<PathKey> all() const { return keys_; }

   private:
    bool add(const PathKey& key);
    bool addBoth(const CallId& call, std::uint32_t callee_key, bool proven);
    bool learnIdent(const wire::ControlFrame& frame, const wire::Ident& ident);

    std::vector<PathKey> keys_;  // the least recently shown first
};

// The candidate a CallBurst or another call request shows: its claimed ends and seq under the key
// its block carries. None for a frame that shows no direction's key.
std::optional<PathKey> candidateOf(const wire::ControlFrame& frame, std::uint32_t key);

}  // namespace ultra::monitor

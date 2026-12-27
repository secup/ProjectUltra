#pragma once

// The checksum keys of the calls a listener hears (docs/design/monitor.md, How a call opens). A
// call request read without its key only shows a candidate; the first DATA frame whose CRC passes
// under a candidate proves it. Several candidates of one call are held side by side, since a retry
// or the answer may show another. A remembered callsign that gives a frame's own key proves it too.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "monitor/names.hpp"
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
    bool continued = false;  // it goes on with an earlier call's, past what that one delivered
};

// One direction of a call under one pair key. `turn` is the latest known (link.md, Turn hand-over),
// and it is mixed into the keys below; the caller's first transfer is turn 0.
struct PathKey {
    CallId call;
    // A guess where only a TurnOver or a Disconnect showed the call, until its callee's key is
    // known.
    bool from_caller;
    std::uint32_t pair;
    std::uint16_t turn = 0;
    // The called station's, once known: both directions come from it, and one proves the other.
    std::optional<std::uint32_t> callee_key{};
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
    // Turns tried past the latest heard, on a call's proven keys: a turn costs a Grant and either
    // an Empty or a burst, so this many pass only while the listener misses all of them.
    static constexpr std::uint16_t kTurnsAhead = 3;
    // Turns tried before the latest heard, for what was held back: more than pass between two
    // Idents of a station, ten minutes at most (session.md) and either would have opened it, since
    // a turn is a transmission of each end. Each one tried costs every block held another 2^-32
    // too.
    static constexpr std::uint16_t kTurnsBack = 256;

    // The keys a decoded control frame shows, its block's own `key` (wire::keyOfBlock); true when
    // one was new.
    bool learn(const wire::ControlFrame& frame, std::uint32_t key);

    // Both directions of a call whose callee's key is known; true when one was new.
    bool addBoth(const CallId& call, std::uint32_t callee_key, bool proven);

    // The key a DATA block, or a control frame of this sender and receiver, was sealed with, in the
    // turn it was. `ofEarlierData` also looks through the turns before (kTurnsBack).
    std::optional<PathKey> ofData(std::uint32_t key) const;
    std::optional<PathKey> ofEarlierData(std::uint32_t key) const;
    std::optional<PathKey> ofControl(const wire::ControlFrame& frame, std::uint32_t key) const;
    std::optional<PathKey> ofAck(std::span<const std::uint8_t> block) const;
    // Every key from `from` to `to`.
    std::vector<PathKey> ofPath(wire::StationHash from, wire::StationHash to) const;
    // A DATA frame passed under this key, in its turn: that direction's other candidates go.
    void prove(const PathKey& key);
    // The paths whose other direction no key shows.
    std::vector<PathKey> oneSided() const;

    std::vector<PathKey> all() const { return keys_; }
    Names& names() { return names_; }
    const Names& names() const { return names_; }

   private:
    bool add(const PathKey& key);
    std::optional<PathKey> named(const wire::ControlFrame& frame, std::uint32_t key) const;
    bool learnMidCall(const wire::ControlFrame& frame, PathKey shown);
    void reachTurn(const PathKey& shown);
    void makeRoom();
    bool learnIdent(const wire::ControlFrame& frame, const wire::Ident& ident);

    std::vector<PathKey> keys_;  // the least recently shown first
    Names names_;
};

// The candidate a CallBurst or another call request shows: its claimed ends and seq under the key
// its block carries. The caller of a TurnOver's or a
// Disconnect's call is a guess. None for a frame that shows no direction's
// key.
std::optional<PathKey> candidateOf(const wire::ControlFrame& frame, std::uint32_t key);

}  // namespace ultra::monitor

#pragma once

// The two radios on the simulator's air clock, limited to the scored part of a whole call.
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "engine/call_trace.hpp"
#include "sim/air_spans.hpp"
#include "sim/keying.hpp"

namespace ultra::sweep {

struct RadioState {
    sim::KeyState gate{};
    bool clipped = false;  // literal nonzero audio outside the gate, including filter tails
};

enum class AirUse : std::uint8_t {
    Listen,
    Keying,
    DataHead,
    Duplicate,
    Useful,
    Redundant,
    Refused,
    Deaf,
    Lost,
    Ack,
    Control,
    BothKeyed,
    Turnaround,
    Dead,
    Close,
    Late,
    Open,
    Count
};

enum class AirSide : std::uint8_t { Neither, Sender, Receiver, Both };

struct AirCharge {
    AirUse use = AirUse::Listen;
    AirSide side = AirSide::Neither;
    std::optional<std::size_t> key{};     // KeyedSpan in this side's trace
    std::optional<std::size_t> member{};  // slot in the audit's sent list
};

struct AirSlice {
    sim::AirSpan span;
    RadioState sender;
    RadioState receiver;
    AirCharge charge{};
};

// Split [0, elapsed) at both radios' changes and the caller's frame and turn boundaries.
// All boundaries here are already on the air clock. The roles follow the file in either direction.
std::vector<AirSlice> airTimeline(const sim::StationAirSpans& sender,
                                  const sim::StationAirSpans& receiver, SampleTime elapsed,
                                  std::span<const SampleTime> boundaries);

struct TimelineCheck {
    std::optional<SampleTime> broken;      // first missing or multiply charged sample
    std::optional<SampleTime> both_keyed;  // first simultaneous key, even during silent hang
};

// Check the actual rows that go into the totals, including calls with no transmissions.
TimelineCheck checkTimeline(std::span<const AirSlice> rows, SampleTime elapsed);

// One reported key on the station's clock. Compare the integer delay before any rate conversion.
struct KeyDelay {
    SampleTime samples;
    bool past_limit;
};

KeyDelay keyDelay(const engine::CallTrace& key);

}  // namespace ultra::sweep

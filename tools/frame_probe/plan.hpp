#pragma once

// The probe's transmission: known robust frames, the same plan on both ends of a test, so the
// reader knows every frame that was sent without any protocol (docs/design/tools.md).

#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

#include "rx/robust_receiver.hpp"
#include "sync/chirp.hpp"

namespace ultra::probe {

struct ProbeShape {
    std::string_view name;
    rx::RobustShape shape;
};

// Every robust frame a session sends: the connect frames and the short control frame.
std::span<const ProbeShape> probeShapes();

struct PlannedFrame {
    std::size_t shape;               // into probeShapes()
    std::vector<std::uint8_t> info;  // its information block, drawn from its place in the plan
    sync::ChirpOrder order = sync::ChirpOrder::UpDown;
};

// The order each frame's chirp sweeps in: every frame UpDown (a Connect's; the default, so a
// recording made before the option reads as before), every frame DownUp (link's mark on a data
// burst), or the two in turn, UpDown first, each shape in both orders round by round. The blocks
// drawn do not depend on it.
enum class OrderPlan : std::uint8_t { UpDown, DownUp, Alternate };

// `repeats` rounds of every shape.
std::vector<PlannedFrame> probePlan(std::size_t repeats, OrderPlan orders = OrderPlan::UpDown);

struct ProbeAudio {
    std::vector<float> samples;
    std::vector<std::size_t> frame_starts;  // each frame's chirp
};

// The plan on the air at `peak`: kLeadS of silence (a player starting, a radio keying), then each
// frame `copies` times in a row (identical, as a retried frame is), each after `gap_s` of
// silence, and kLeadS after the last.
inline constexpr double kLeadS = 2.0;
ProbeAudio probeAudio(const std::vector<PlannedFrame>& plan, double peak, double gap_s,
                      std::size_t copies);

// The receiver's acceptance: the block is one of the plan's.
bool plannedBlock(std::span<const std::uint8_t> info, const std::vector<PlannedFrame>& plan);

}  // namespace ultra::probe

#pragma once

// One independent call frame or listening window, through the station's entire shape search.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "robust_fer/frame.hpp"
#include "robust_fer/reception.hpp"
#include "rx/acceptance.hpp"
#include "rx/robust_receiver.hpp"
#include "wire/control_frame.hpp"

namespace ultra::robustfer {

enum class CallCase : std::uint8_t { Connect, Answer, Disconnect, Listen, Peer };

constexpr bool listening(CallCase kind) {
    return kind == CallCase::Listen || kind == CallCase::Peer;
}

struct ControlSetup {
    FrameSetup channel;
    CallCase kind;
};

struct ControlDecision {
    SampleTime latency_samples;  // from the accepted frame's last symbol
    LiveReport push;
    Modulation modem;
};

struct ControlResult {
    bool decoded = false;  // first live wire acceptance matches the sent block and modem
    bool finish_only = false;
    bool found = false;
    std::size_t chirps = 0;
    std::size_t failures = 0;
    std::size_t rejected = 0;  // decoded, but no legal control
    std::size_t accepted = 0;
    std::size_t at_finish = 0;  // subset of accepted
    std::size_t wrong = 0;
    std::size_t connects = 0;
    std::optional<ControlDecision> decision;  // first live wire acceptance, even if wrong
    std::vector<LiveReport> work_pushes;
    double rx_s = 0.0;
    double longest_push_s = 0.0;
    double finish_s = 0.0;
    rx::DecodeWork live_work{};
    rx::DecodeWork finish_work{};
};

// By default the trials use kSender calling kReceiver. Seal every control,
// including the answer, under the callsign key of the actual callee.
std::uint32_t calleeKey();
// The expected block is for scoring alone. The listener knows only its station acceptance.
std::vector<std::uint8_t> controlBlock(const wire::ControlFrame& frame,
                                       std::uint32_t callee_key = calleeKey());
ControlResult judgeControl(const Reception& heard, std::span<const std::uint8_t> sent,
                           const rx::Acceptance& accepts);

class ControlRunner {
   public:
    explicit ControlRunner(const ControlSetup& setup);
    ControlResult run(std::uint64_t seed) const;

   private:
    ControlSetup setup_;
    std::vector<rx::RobustShape> shapes_;
};

}  // namespace ultra::robustfer

#include "frame_probe/plan.hpp"

#include <algorithm>
#include <array>

#include "base/splitmix64.hpp"
#include "base/units.hpp"
#include "fec/codec.hpp"
#include "tx/control_tx.hpp"
#include "tx/robust_frame.hpp"
#include "wire/control_frame.hpp"

namespace ultra::probe {

namespace {

// A fixed seed: both ends draw the same blocks.
constexpr std::uint64_t kPlanSeed = 0x5052'4F42'4500'0001ULL;

}  // namespace

std::span<const ProbeShape> probeShapes() {
    constexpr auto kModem = tx::kControlModulation;
    static const std::array<ProbeShape, 2> shapes{{
        {.name = "spread connect",
         .shape = {kModem, tx::controlCode(kModem, wire::kLongContentBytes)}},
        {.name = "spread control",
         .shape = {kModem, tx::controlCode(kModem, wire::kShortContentBytes)}},
    }};
    return shapes;
}

std::vector<PlannedFrame> probePlan(std::size_t repeats, OrderPlan orders) {
    const auto shapes = probeShapes();
    std::vector<PlannedFrame> plan;
    std::uint64_t state = kPlanSeed;
    for (std::size_t round = 0; round < repeats; ++round) {
        for (std::size_t shape = 0; shape < shapes.size(); ++shape) {
            PlannedFrame frame{
                .shape = shape,
                .info = std::vector<std::uint8_t>(shapes[shape].shape.code.info_bits / 8)};
            for (std::uint8_t& byte : frame.info)
                byte = static_cast<std::uint8_t>(splitmix64Next(state) >> 56U);
            // In turn frame by frame, and each round starting where the last left off: with an
            // even number of shapes a frame-by-frame turn alone would give each shape one order.
            const bool down_up = orders == OrderPlan::DownUp ||
                                 (orders == OrderPlan::Alternate && (round + shape) % 2 == 1);
            frame.order = down_up ? sync::ChirpOrder::DownUp : sync::ChirpOrder::UpDown;
            plan.push_back(std::move(frame));
        }
    }
    return plan;
}

ProbeAudio probeAudio(const std::vector<PlannedFrame>& plan, double peak, double gap_s,
                      std::size_t copies) {
    const auto shapes = probeShapes();
    ProbeAudio audio;
    audio.samples.resize(static_cast<std::size_t>(kLeadS * kSampleRateHz));
    std::vector<fec::Codec> codecs;
    codecs.reserve(shapes.size());
    for (const ProbeShape& shape : shapes)
        codecs.emplace_back(shape.shape.code);
    for (const PlannedFrame& frame : plan) {
        const rx::RobustShape& shape = shapes[frame.shape].shape;
        std::vector<std::uint8_t> air(shape.code.air_bits / 8);
        codecs[frame.shape].encode(frame.info, air);
        const std::vector<std::vector<std::uint8_t>> member{std::move(air)};
        const std::vector<float> samples = tx::robustBurst(
            shape.modulation, member, shape.code.air_bits, peak, {Band::Wide, frame.order});
        for (std::size_t copy = 0; copy < copies; ++copy) {
            if (!audio.frame_starts.empty())
                audio.samples.resize(audio.samples.size() +
                                     static_cast<std::size_t>(gap_s * kSampleRateHz));
            audio.frame_starts.push_back(audio.samples.size());
            audio.samples.insert(audio.samples.end(), samples.begin(), samples.end());
        }
    }
    audio.samples.resize(audio.samples.size() + static_cast<std::size_t>(kLeadS * kSampleRateHz));
    return audio;
}

bool plannedBlock(std::span<const std::uint8_t> info, const std::vector<PlannedFrame>& plan) {
    return std::any_of(plan.begin(), plan.end(), [&](const PlannedFrame& frame) {
        return std::equal(info.begin(), info.end(), frame.info.begin(), frame.info.end());
    });
}

}  // namespace ultra::probe

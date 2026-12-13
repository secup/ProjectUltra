#include "frame_probe/plan.hpp"

#include <algorithm>
#include <array>

#include "base/splitmix64.hpp"
#include "base/units.hpp"
#include "fec/codec.hpp"
#include "phy/robust.hpp"
#include "tx/robust_frame.hpp"

namespace ultra::probe {

namespace {

constexpr fec::CodeSpec kConnect{.info_bits = 320, .air_bits = 1296};
constexpr fec::CodeSpec kFastConnect{.info_bits = 320, .air_bits = 648};
constexpr fec::CodeSpec kControl{.info_bits = 160, .air_bits = 648};
constexpr fec::CodeSpec kControlDqpsk{.info_bits = 160, .air_bits = 656};

constexpr std::array<ProbeShape, 6> kShapes{{
    {.name = "16-FSK connect 320/1296",
     .shape = {.modulation = Modulation::Fsk16, .code = kConnect}},
    {.name = "16-FSK control 160/648",
     .shape = {.modulation = Modulation::Fsk16, .code = kControl}},
    {.name = "DBPSK connect 320/1296",
     .shape = {.modulation = Modulation::Dbpsk, .code = kConnect}},
    {.name = "DBPSK fast connect 320/648",
     .shape = {.modulation = Modulation::Dbpsk, .code = kFastConnect}},
    {.name = "DBPSK control 160/648", .shape = {.modulation = Modulation::Dbpsk, .code = kControl}},
    {.name = "DQPSK control 160/656",
     .shape = {.modulation = Modulation::Dqpsk, .code = kControlDqpsk}},
}};

// A fixed seed: both ends draw the same blocks.
constexpr std::uint64_t kPlanSeed = 0x5052'4F42'4500'0001ULL;

}  // namespace

std::span<const ProbeShape> probeShapes() {
    return kShapes;
}

std::vector<PlannedFrame> probePlan(std::size_t repeats, OrderPlan orders) {
    std::vector<PlannedFrame> plan;
    std::uint64_t state = kPlanSeed;
    for (std::size_t round = 0; round < repeats; ++round) {
        for (std::size_t shape = 0; shape < kShapes.size(); ++shape) {
            PlannedFrame frame{
                .shape = shape,
                .info = std::vector<std::uint8_t>(kShapes[shape].shape.code.info_bits / 8)};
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
    ProbeAudio audio;
    audio.samples.resize(static_cast<std::size_t>(kLeadS * kSampleRateHz));
    std::vector<fec::Codec> codecs;
    codecs.reserve(kShapes.size());
    for (const ProbeShape& shape : kShapes)
        codecs.emplace_back(shape.shape.code);
    for (const PlannedFrame& frame : plan) {
        const rx::RobustShape& shape = kShapes[frame.shape].shape;
        std::vector<std::uint8_t> air(shape.code.air_bits / 8);
        codecs[frame.shape].encode(frame.info, air);
        const std::vector<std::vector<std::uint8_t>> member{std::move(air)};
        const std::vector<float> samples =
            tx::robustBurst(shape.modulation, member, shape.code.air_bits, peak, frame.order);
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

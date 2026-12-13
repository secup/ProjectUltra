#include "tx/tx_job.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <numbers>

#include "base/units.hpp"
#include "tx/robust_frame.hpp"

namespace ultra::tx {

namespace {

constexpr double kLeadInHz = 1500.0;
constexpr double kLeadInRampS = 0.005;

}  // namespace

std::vector<float> voxLeadIn(std::size_t samples, double peak) {
    const auto ramp =
        std::min(static_cast<std::size_t>(std::lround(kLeadInRampS * kSampleRateHz)), samples / 2);
    std::vector<float> tone(samples);
    for (std::size_t n = 0; n < samples; ++n) {
        const std::size_t from_edge = std::min(n, samples - 1 - n);
        const double envelope =
            from_edge >= ramp
                ? 1.0
                : 0.5 - 0.5 * std::cos(std::numbers::pi * static_cast<double>(from_edge) /
                                       static_cast<double>(ramp));
        const double phase =
            2.0 * std::numbers::pi * kLeadInHz * static_cast<double>(n) / kSampleRateHz;
        tone[n] = static_cast<float>(peak * envelope * std::sin(phase));
    }
    return tone;
}

std::vector<float> renderJob(const TxJob& job, double peak, std::size_t lead_in) {
    std::vector<float> audio = voxLeadIn(lead_in, peak);
    if (job.shape == TxShape::RobustBurst && !job.frames.empty()) {
        const TxFrame& first = job.frames.front();
        std::vector<std::vector<std::uint8_t>> members;
        members.reserve(job.frames.size());
        for (const TxFrame& frame : job.frames) {
            assert(frame.modulation == first.modulation && frame.air_bits == first.air_bits);
            members.push_back(frame.air);
        }
        const std::vector<float> rendered =
            robustBurst(first.modulation, members, first.air_bits, peak, job.order);
        audio.insert(audio.end(), rendered.begin(), rendered.end());
        return audio;
    }
    for (const TxFrame& frame : job.frames) {
        const std::vector<float> rendered =
            robustFrame(frame.modulation, frame.air, frame.air_bits, peak);
        audio.insert(audio.end(), rendered.begin(), rendered.end());
    }
    return audio;
}

}  // namespace ultra::tx

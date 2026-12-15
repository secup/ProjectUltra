#include "tx/tx_job.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>
#include <vector>

#include "base/units.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/ofdm_render_cache.hpp"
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

namespace {

// An OfdmBurst job's audio (ofdmBurst, or the cache's burst): every frame one member of the job's
// rung and geometry.
std::vector<float> ofdmBurstAudio(const TxJob& job, double peak, OfdmRenderCache* cache) {
    assert(job.geometry != nullptr);
    const std::size_t air_bits = job.frames.front().air_bits;
    const std::optional<phy::OfdmShape> shape = phy::ofdmShape(*job.geometry, job.rung, air_bits);
    assert(shape);
    const phy::OfdmTables tables = phy::ofdmTables(*shape);
    std::vector<std::vector<std::uint8_t>> airs;
    airs.reserve(job.frames.size());
    for (const TxFrame& frame : job.frames) {
        assert(frame.air_bits == air_bits);
        airs.push_back(frame.air);
    }
    const OfdmBurstAirs burst_airs{.descriptor = job.descriptor_air, .members = airs};
    if (cache != nullptr) return cache->burst(tables, job.rung, burst_airs, job.order).samples;
    return ofdmBurst(tables, job.rung, burst_airs, job.order, peak).samples;
}

}  // namespace

std::vector<float> renderJob(const TxJob& job, std::size_t lead_in, OfdmRenderCache& cache) {
    if (job.shape != TxShape::OfdmBurst || job.frames.empty())
        return renderJob(job, cache.peak(), lead_in);
    std::vector<float> audio = voxLeadIn(lead_in, cache.peak());
    const std::vector<float> rendered = ofdmBurstAudio(job, cache.peak(), &cache);
    audio.insert(audio.end(), rendered.begin(), rendered.end());
    return audio;
}

std::vector<float> renderJob(const TxJob& job, double peak, std::size_t lead_in) {
    std::vector<float> audio = voxLeadIn(lead_in, peak);
    if (job.shape == TxShape::OfdmBurst && !job.frames.empty()) {
        const std::vector<float> rendered = ofdmBurstAudio(job, peak, nullptr);
        audio.insert(audio.end(), rendered.begin(), rendered.end());
        return audio;
    }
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

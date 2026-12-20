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

std::vector<float> voxLeadIn(std::size_t samples, double peak) {
    const std::size_t ramp = std::min(static_cast<std::size_t>(kVoxLeadInRamp), samples / 2);
    std::vector<float> tone(samples);
    for (std::size_t n = 0; n < samples; ++n) {
        const std::size_t from_edge = std::min(n, samples - 1 - n);
        const double envelope =
            from_edge >= ramp
                ? 1.0
                : 0.5 - 0.5 * std::cos(std::numbers::pi * static_cast<double>(from_edge) /
                                       static_cast<double>(ramp));
        const double phase =
            2.0 * std::numbers::pi * kChannelCentreHz * static_cast<double>(n) / kSampleRateHz;
        tone[n] = static_cast<float>(peak * envelope * std::sin(phase));
    }
    return tone;
}

namespace {

OfdmJobFrames ofdmJobFrames(const TxJob& job) {
    const std::size_t air_bits = job.frames.front().air_bits;
    const std::optional<phy::OfdmShape> shape =
        phy::ofdmShape(phy::ofdmOf(job.band), job.rung, air_bits);
    assert(shape);
    if (!shape) return {};  // a job tx built: its rung and size always have a shape
    OfdmJobFrames out{.tables = phy::ofdmTables(*shape), .airs = {}};
    out.airs.reserve(job.frames.size());
    for (const TxFrame& frame : job.frames) {
        assert(frame.air_bits == air_bits);
        out.airs.push_back(frame.air);
    }
    return out;
}

// An OfdmBurst job's audio (ofdmBurst, or the cache's burst).
std::vector<float> ofdmBurstAudio(const TxJob& job, double peak, OfdmRenderCache* cache) {
    const OfdmJobFrames f = ofdmJobFrames(job);
    const OfdmBurstAirs burst_airs{.descriptor = job.descriptor_air,
                                   .members = f.airs,
                                   .anchored = job.anchored,
                                   .anchor = job.chirp};
    if (cache != nullptr) return cache->burst(f.tables, job.rung, burst_airs, job.order).samples;
    return ofdmBurst(f.tables, job.rung, burst_airs, job.order, peak).samples;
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

OfdmJobFeed::OfdmJobFeed(const TxJob& job, OfdmRenderCache& cache)
    : OfdmJobFeed(job, cache, ofdmJobFrames(job)) {}

OfdmJobFeed::OfdmJobFeed(const TxJob& job, OfdmRenderCache& cache, OfdmJobFrames frames)
    : tables_(std::move(frames.tables)),
      rung_(job.rung),
      airs_(std::move(frames.airs)),
      descriptor_(job.descriptor_air),
      anchored_(job.anchored),
      anchor_(job.chirp),
      order_(job.order),
      band_(job.band),
      cache_(&cache) {
    assert(job.shape == TxShape::OfdmBurst && !job.frames.empty());
    const bool descriptor = !descriptor_.empty();
    const OfdmBurstLayout layout =
        ofdmBurstLayout(tables_.shape, airs_.size(), descriptor, anchored_, anchor_);
    // The head carries member 0 when there is no descriptor; the last frame ends at the whole.
    for (std::size_t k = descriptor ? 0 : 1; k <= airs_.size(); ++k)
        frame_ends_.push_back(layout.lead + layout.places.memberStart(k));
    frame_ends_.back() = layout.total;
    cache_->beginBurst();
}

double OfdmJobFeed::peak() const {
    return cache_->peak();
}

OfdmFrameOnAir OfdmJobFeed::next() {
    assert(!done());
    const std::size_t k = next_++;
    if (k == 0)
        return cache_->head(
            tables_, rung_,
            {.descriptor = descriptor_, .members = airs_, .anchored = anchored_, .anchor = anchor_},
            order_);
    // Frame k is member k - 1 after a descriptor's head, member k after a head that carries member
    // 0.
    return cache_->member(tables_, rung_, airs_[descriptor_.empty() ? k : k - 1]);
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
            robustBurst(first.modulation, members, first.air_bits, peak,
                        {.band = job.band, .order = job.order, .length = job.chirp});
        audio.insert(audio.end(), rendered.begin(), rendered.end());
        return audio;
    }
    for (const TxFrame& frame : job.frames) {
        const std::vector<std::vector<std::uint8_t>> one{frame.air};
        const std::vector<float> rendered =
            robustBurst(frame.modulation, one, frame.air_bits, peak,
                        {.band = job.band, .order = sync::ChirpOrder::UpDown, .length = job.chirp});
        audio.insert(audio.end(), rendered.begin(), rendered.end());
    }
    return audio;
}

}  // namespace ultra::tx

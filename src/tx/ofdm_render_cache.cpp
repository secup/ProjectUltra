#include "tx/ofdm_render_cache.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace ultra::tx {

OfdmRenderCache::OfdmRenderCache(double peak) : peak_(peak) {
    assert(peak > 0.0);
}

OfdmRenderCache::Key OfdmRenderCache::memberKey(const phy::OfdmTables& tables, RungCode rung,
                                                std::span<const std::uint8_t> air) {
    return {.head = false,
            .fft_size = tables.shape.geometry.fft_size,
            .carriers = tables.shape.geometry.carriers,
            .rung = rung.value,
            .order = sync::ChirpOrder::UpDown,
            .air = {air.begin(), air.end()}};
}

// A head's key: its descriptor's air (rung kNoRung), or member 0's with the rung.
OfdmRenderCache::Key OfdmRenderCache::headKey(const phy::OfdmTables& tables, RungCode rung,
                                              std::span<const std::uint8_t> first,
                                              sync::ChirpOrder order) {
    return {.head = true,
            .fft_size = tables.shape.geometry.fft_size,
            .carriers = tables.shape.geometry.carriers,
            .rung = rung.value,
            .order = order,
            .air = {first.begin(), first.end()}};
}

template <class Render>
const OfdmFrameOnAir& OfdmRenderCache::frame(const Key& key, Render render) {
    const auto kept = std::ranges::find(entries_, key, &Entry::key);
    if (kept != entries_.end()) {
        kept->used = bursts_;
        return kept->frame;
    }
    ++renders_;
    entries_.push_back({.key = key, .frame = render(), .used = bursts_});
    return entries_.back().frame;
}

void OfdmRenderCache::prepare(const phy::OfdmTables& tables, RungCode rung,
                              std::span<const std::uint8_t> air) {
    (void)frame(memberKey(tables, rung, air),
                [&] { return ofdmBurstMember(tables, rung, air, peak_); });
}

void OfdmRenderCache::prepareHead(const phy::OfdmTables& tables,
                                  std::span<const std::uint8_t> descriptor,
                                  sync::ChirpOrder order) {
    assert(!descriptor.empty());
    const OfdmBurstAirs airs{.descriptor = descriptor, .members = {}};
    (void)frame(headKey(tables, kNoRung, descriptor, order),
                [&] { return ofdmBurstHead(tables, kNoRung, airs, order, peak_); });
}

OfdmBurst OfdmRenderCache::burst(const phy::OfdmTables& tables, RungCode rung,
                                 const OfdmBurstAirs& airs, sync::ChirpOrder order) {
    assert(!airs.members.empty());
    ++bursts_;
    const bool descriptor = !airs.descriptor.empty();
    const Key head = descriptor ? headKey(tables, kNoRung, airs.descriptor, order)
                                : headKey(tables, rung, airs.members[0], order);
    std::vector<OfdmFrameOnAir> frames;
    frames.reserve(airs.members.size() + 1);
    frames.push_back(frame(head, [&] { return ofdmBurstHead(tables, rung, airs, order, peak_); }));
    for (std::size_t k = descriptor ? 0 : 1; k < airs.members.size(); ++k) {
        const std::span<const std::uint8_t> air = airs.members[k];
        frames.push_back(frame(memberKey(tables, rung, air),
                               [&] { return ofdmBurstMember(tables, rung, air, peak_); }));
    }
    std::erase_if(entries_, [&](const Entry& e) { return bursts_ - e.used >= kKeptBursts; });
    return assembleBurst(tables.shape, frames, airs.members.size(), descriptor, peak_);
}

}  // namespace ultra::tx

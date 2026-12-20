#include "tx/ofdm_render_cache.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace ultra::tx {
namespace {

std::optional<sync::ChirpLength> anchorOf(const OfdmBurstAirs& airs) {
    return airs.anchored ? std::optional(airs.anchor) : std::nullopt;
}

}  // namespace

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
            .anchor = std::nullopt,
            .air = {air.begin(), air.end()}};
}

// A head's key: its descriptor's air (rung kNoRung), or member 0's with the rung.
OfdmRenderCache::Key OfdmRenderCache::headKey(const phy::OfdmTables& tables, RungCode rung,
                                              std::span<const std::uint8_t> first,
                                              sync::ChirpOrder order,
                                              std::optional<sync::ChirpLength> anchor) {
    return {.head = true,
            .fft_size = tables.shape.geometry.fft_size,
            .carriers = tables.shape.geometry.carriers,
            .rung = rung.value,
            .order = order,
            .anchor = anchor,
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
    (void)member(tables, rung, air);
}

void OfdmRenderCache::prepareHead(const phy::OfdmTables& tables,
                                  std::span<const std::uint8_t> descriptor, sync::ChirpOrder order,
                                  bool anchored, sync::ChirpLength anchor) {
    assert(!descriptor.empty());
    const OfdmBurstAirs airs{
        .descriptor = descriptor, .members = {}, .anchored = anchored, .anchor = anchor};
    (void)frame(headKey(tables, kNoRung, descriptor, order, anchorOf(airs)),
                [&] { return ofdmBurstHead(tables, kNoRung, airs, order, peak_); });
}

void OfdmRenderCache::beginBurst() {
    std::erase_if(entries_, [&](const Entry& e) { return bursts_ - e.used >= kKeptBursts; });
    ++bursts_;
}

// A head is keyed by its descriptor's air (rung kNoRung), or member 0's with the rung.
OfdmFrameOnAir OfdmRenderCache::head(const phy::OfdmTables& tables, RungCode rung,
                                     const OfdmBurstAirs& airs, sync::ChirpOrder order) {
    assert(!airs.members.empty());
    const Key key = airs.descriptor.empty()
                        ? headKey(tables, rung, airs.members[0], order, anchorOf(airs))
                        : headKey(tables, kNoRung, airs.descriptor, order, anchorOf(airs));
    return frame(key, [&] { return ofdmBurstHead(tables, rung, airs, order, peak_); });
}

OfdmFrameOnAir OfdmRenderCache::member(const phy::OfdmTables& tables, RungCode rung,
                                       std::span<const std::uint8_t> air) {
    return frame(memberKey(tables, rung, air),
                 [&] { return ofdmBurstMember(tables, rung, air, peak_); });
}

OfdmBurst OfdmRenderCache::burst(const phy::OfdmTables& tables, RungCode rung,
                                 const OfdmBurstAirs& airs, sync::ChirpOrder order) {
    beginBurst();
    const bool descriptor = !airs.descriptor.empty();
    std::vector<OfdmFrameOnAir> frames;
    frames.reserve(airs.members.size() + 1);
    frames.push_back(head(tables, rung, airs, order));
    for (std::size_t k = descriptor ? 0 : 1; k < airs.members.size(); ++k)
        frames.push_back(member(tables, rung, airs.members[k]));
    return assembleBurst(tables.shape, frames, airs, peak_);
}

}  // namespace ultra::tx

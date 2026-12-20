#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "ofdm_frames.hpp"
#include "phy/ofdm.hpp"
#include "sync/chirp.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/ofdm_render_cache.hpp"

namespace ultra::tx {

namespace {

constexpr double kPeak = 0.5;

using Airs = std::vector<std::vector<std::uint8_t>>;

// A burst's fixed parts: its member shape, rung and descriptor.
struct BurstBase {
    const phy::OfdmTables& tables;
    RungCode rung;
    std::span<const std::uint8_t> descriptor;
};

// The cache's burst against ofdmBurst rendered from nothing: the same samples and layout.
bool sameAsFresh(OfdmRenderCache& cache, const BurstBase& base, const Airs& members,
                 sync::ChirpOrder order, sync::ChirpLength anchor = sync::ChirpLength::Full) {
    const OfdmBurstAirs airs{
        .descriptor = base.descriptor, .members = members, .anchored = true, .anchor = anchor};
    const OfdmBurst cached = cache.burst(base.tables, base.rung, airs, order);
    const OfdmBurst fresh = ofdmBurst(base.tables, base.rung, airs, order, kPeak);
    return cached.samples == fresh.samples && cached.layout.total == fresh.layout.total &&
           cached.layout.lead == fresh.layout.lead;
}

}  // namespace

// A burst assembled from cached frames is ofdmBurst's, sample for sample, also when a resend puts
// a cached member next to other neighbours, first after the head or last: the joins are made at
// assembly, never kept. Rung 4, where the join pass cuts most (tx.md, Member joins).
ULTRA_TEST(aBurstFromCachedFramesIsTheFreshBurst) {
    const RungCode rung{4};
    const std::optional<BuiltFrame> frame = designFrame(phy::kWideOfdm, rung);
    CHECK(frame.has_value());
    if (!frame) return;
    std::uint64_t state = 0x6361636865;  // "cache"
    Airs pool;
    for (std::size_t k = 0; k < 4; ++k)
        pool.push_back(seededAir(frame->air.size(), state));
    const std::vector<std::uint8_t> descriptor = seededAir(kDescriptorAirBits / 8, state);
    const BurstBase base{.tables = frame->tables, .rung = rung, .descriptor = descriptor};
    const BurstBase bare{.tables = frame->tables, .rung = rung, .descriptor = {}};
    OfdmRenderCache cache(kPeak);

    CHECK(sameAsFresh(cache, base, {pool[0], pool[1], pool[2]}, sync::ChirpOrder::UpDown));
    CHECK(cache.renders() == 4);  // the head and three members
    // The resend: member 2 right after the head, member 0 last, one new member between.
    CHECK(sameAsFresh(cache, base, {pool[2], pool[3], pool[0]}, sync::ChirpOrder::UpDown));
    CHECK(cache.renders() == 5);  // only the new member
    // A head is its order's: the other order renders a head of its own.
    CHECK(sameAsFresh(cache, base, {pool[0], pool[2], pool[3]}, sync::ChirpOrder::DownUp));
    CHECK(cache.renders() == 6);
    // No descriptor: the head is member 0 with the chirp, cached apart from member 0 alone.
    CHECK(sameAsFresh(cache, bare, {pool[3], pool[0]}, sync::ChirpOrder::UpDown));
    CHECK(cache.renders() == 7);
    // A head is its anchor's length's: the Short anchor renders a head of its own.
    CHECK(sameAsFresh(cache, base, {pool[0], pool[2], pool[3]}, sync::ChirpOrder::UpDown,
                      sync::ChirpLength::Short));
    CHECK(cache.renders() == 8);
}

// A frame prepared ahead is the one the burst uses; a frame unused for kKeptBursts bursts is
// dropped.
ULTRA_TEST(aPreparedFrameIsReusedAndAnUnusedOneDropped) {
    const RungCode rung{9};
    const std::optional<BuiltFrame> frame = designFrame(phy::kWideOfdm, rung);
    CHECK(frame.has_value());
    if (!frame) return;
    std::uint64_t state = 0x6168656164;  // "ahead"
    Airs pool;
    for (std::size_t k = 0; k < 3; ++k)
        pool.push_back(seededAir(frame->air.size(), state));
    const std::vector<std::uint8_t> descriptor = seededAir(kDescriptorAirBits / 8, state);
    const BurstBase base{.tables = frame->tables, .rung = rung, .descriptor = descriptor};
    OfdmRenderCache cache(kPeak);
    cache.prepare(frame->tables, rung, pool[0]);
    cache.prepare(frame->tables, rung, pool[1]);
    CHECK(cache.renders() == 2 && cache.frames() == 2);
    CHECK(sameAsFresh(cache, base, {pool[0], pool[1]}, sync::ChirpOrder::UpDown));
    CHECK(cache.renders() == 3);  // the head only
    // Two bursts without member 1: dropped as the burst after the second begins.
    CHECK(sameAsFresh(cache, base, {pool[0], pool[2]}, sync::ChirpOrder::UpDown));
    CHECK(sameAsFresh(cache, base, {pool[0], pool[2]}, sync::ChirpOrder::UpDown));
    CHECK(cache.frames() == 4);
    cache.beginBurst();
    CHECK(cache.frames() == 3);
    CHECK(sameAsFresh(cache, base, {pool[1], pool[2]}, sync::ChirpOrder::UpDown));
    CHECK(cache.renders() == 5);  // member 1 rendered again
}

}  // namespace ultra::tx

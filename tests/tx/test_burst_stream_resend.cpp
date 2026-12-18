// Streamed resends and re-cuts (tx.md, Streaming is on, items 3 and 4): the engine streams a burst
// from the render cache (OfdmJobFeed: the head, then each member, each frame rendered once and
// reused), so a resend puts cached members next to new neighbours, and a re-cut brings a cold
// rung's frames into a cache warm with another's. Each streamed burst is the fresh batch burst bit
// for bit, never stops, certifies and keeps the mask: the joins are made as the frames stream,
// never kept with a frame.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "ofdm_frames.hpp"
#include "phy/ofdm.hpp"
#include "streamed_burst.hpp"
#include "sync/chirp.hpp"
#include "tx/band_filter.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/ofdm_render_cache.hpp"
#include "tx/release_bound.hpp"

namespace ultra::tx {

namespace {

constexpr double kPeak = 0.5;
using Airs = std::vector<std::vector<std::uint8_t>>;

// One rung's frame and a pool of its members' airs.
struct RungPool {
    BuiltFrame frame;
    RungCode rung;
    Airs pool;
};
std::optional<RungPool> rungPool(RungCode rung, std::size_t size, std::uint64_t& state) {
    std::optional<BuiltFrame> frame = designFrame(phy::kWideOfdm, rung);
    if (!frame) return std::nullopt;
    Airs pool;
    for (std::size_t k = 0; k < size; ++k)
        pool.push_back(seededAir(frame->air.size(), state));
    return RungPool{.frame = std::move(*frame), .rung = rung, .pool = std::move(pool)};
}

// A burst's head: its descriptor, whether the anchor goes, the anchor's chirp order.
struct Head {
    std::span<const std::uint8_t> descriptor;
    bool anchored = true;
    sync::ChirpOrder order = sync::ChirpOrder::UpDown;
};

// The burst of `members` (indices into the pool) streamed from the cache as the engine feeds it,
// against ofdmBurst rendered from nothing: the same samples, no stop, every core certified, the
// mask kept.
bool streamsAsFresh(OfdmRenderCache& cache, const RungPool& p, std::span<const std::size_t> members,
                    const Head& head) {
    Airs airs;
    for (const std::size_t k : members)
        airs.push_back(p.pool[k]);
    const OfdmBurstAirs burst{
        .descriptor = head.descriptor, .members = airs, .anchored = head.anchored};
    cache.beginBurst();
    std::vector<OfdmFrameOnAir> frames{cache.head(p.frame.tables, p.rung, burst, head.order)};
    for (const std::vector<std::uint8_t>& air : airs)
        frames.push_back(cache.member(p.frame.tables, p.rung, air));
    const phy::OfdmGeometry& g = phy::kWideOfdm;
    const Streamed s = streamed(frames, kPeak, g, ofdmBurstTaps(g));
    const OfdmBurst fresh = ofdmBurst(p.frame.tables, p.rung, burst, head.order, kPeak);
    return !s.stopped && s.samples == fresh.samples && certifyBurst(s.samples, kPeak).certified &&
           adjacentChannelDbc(s.samples, g) <= kMaskDbc;
}

}  // namespace

// One cache through a call's bursts: a first burst at rung 9; its resend with a cached member
// first after the head, one last and a new one between; the same resend chirpless (S7); a hole
// sent twice side by side (the ARQ's doubled copies); a cold
// re-cut to rung 5 (every member new, the cache warm with rung 9's); and rung 9 again, its frames
// reused beside the re-cut's history. Every one streams as the fresh burst.
ULTRA_TEST(aStreamedResendOrRecutIsTheFreshBurst) {
    std::uint64_t state = 0x726573656e64;  // "resend"
    const std::optional<RungPool> r9 = rungPool(RungCode{9}, 6, state);
    const std::optional<RungPool> r5 = rungPool(RungCode{5}, 5, state);
    CHECK(r9.has_value() && r5.has_value());
    if (!r9 || !r5) return;
    const std::vector<std::uint8_t> descriptor = seededAir(kDescriptorAirBits / 8, state);
    const Head up{.descriptor = descriptor};
    const Head chirpless{.descriptor = descriptor, .anchored = false};
    const Head down{.descriptor = descriptor, .order = sync::ChirpOrder::DownUp};
    OfdmRenderCache cache(kPeak);
    const std::size_t first[] = {0, 1, 2, 3};
    CHECK(streamsAsFresh(cache, *r9, first, up));
    const std::size_t resend[] = {2, 4, 0};
    CHECK(streamsAsFresh(cache, *r9, resend, up));
    CHECK(streamsAsFresh(cache, *r9, resend, chirpless));
    const std::size_t doubled[] = {4, 4, 1};  // a hole's two copies side by side
    CHECK(streamsAsFresh(cache, *r9, doubled, up));
    const std::size_t recut[] = {0, 1, 2, 3, 4};
    CHECK(streamsAsFresh(cache, *r5, recut, down));
    const std::size_t again[] = {5, 3, 1};
    CHECK(streamsAsFresh(cache, *r9, again, up));
}

}  // namespace ultra::tx

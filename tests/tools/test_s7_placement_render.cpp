// The placement transmitter before padding, filtering and the channel (tools.md, s7_placement).

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>

#include "base/rung.hpp"
#include "check.hpp"
#include "s7_placement/render.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/release_bound.hpp"
#include "tx/streamed_burst.hpp"

namespace ultra::placement {
namespace {

// W2 (docs/study/s7_structure). The other cell axes act only after transmission.
constexpr std::array kGridRungs{RungCode{4}, RungCode{7}, RungCode{13}};
constexpr std::uint64_t kFirstSeed = 78901;
constexpr std::uint64_t kLastSeed = 79300;

struct Counts {
    std::size_t bursts = 0;
    std::size_t missed = 0;
    std::size_t certified_misses = 0;
    std::size_t stops = 0;
    std::size_t non_unit = 0;
};

void compare(std::span<const tx::OfdmFrameOnAir> frames, RungCode rung, std::uint64_t seed,
             Counts& counts) {
    const auto& taps = tx::ofdmBurstTaps(kGeometry);
    const auto raw = tx::assembleMembers(frames, tx::limitLevel(kGeometry, 1.0), taps);
    const auto placed = joinFrames(frames);
    const auto sent = tx::streamed(frames, 1.0, kGeometry, taps);
    ++counts.bursts;
    if (!raw.join.reached) {
        ++counts.missed;
        if (tx::certifyBurst(raw.samples, 1.0).certified) {
            ++counts.certified_misses;
            if (counts.certified_misses == 1)
                std::printf("first certified miss: rung %u seed %llu\n",
                            static_cast<unsigned>(rung.value),
                            static_cast<unsigned long long>(seed));
        }
    }
    if (sent.stopped) ++counts.stops;
    const bool changed = placed.samples != raw.samples;
    if (changed) ++counts.non_unit;
    const bool equal = !sent.samples.empty() && sent.samples == placed.samples;
    if (sent.stopped || changed || !equal)
        std::printf("placement mismatch: rung %u seed %llu\n", static_cast<unsigned>(rung.value),
                    static_cast<unsigned long long>(seed));
    CHECK(!sent.stopped);
    CHECK(!changed);
    CHECK(equal);
    CHECK(placed.frame_starts.size() == kMembers + 1);
    CHECK(!placed.frame_starts.empty() &&
          placed.frame_starts.front() == frames.front().frame_start);
}

void checkSeeds(RungCode rung, std::uint64_t last) {
    Counts counts;
    for (std::uint64_t seed = kFirstSeed; seed <= last; ++seed) {
        Recording rec{};
        rec.seed = seed;
        compare(renderFrames(rung, rec), rung, seed, counts);
    }
    std::printf(
        "rung %u: %zu bursts, %zu missed, %zu certified misses, %zu stops, "
        "%zu non-unit gains\n",
        static_cast<unsigned>(rung.value), counts.bursts, counts.missed, counts.certified_misses,
        counts.stops, counts.non_unit);
    CHECK(counts.bursts == last - kFirstSeed + 1);
}

}  // namespace

ULTRA_TEST(placementMatchesTheStream) {
    for (const RungCode rung : kGridRungs)
        checkSeeds(rung, kFirstSeed);

    // Off grid, raise the last DATA from the reserved level to unit PEP. A missed level
    // that still certifies must go out unchanged, including the descriptor's precursor.
    Recording rec{};
    rec.seed = 1;
    const RungCode rung{13};
    auto frames = renderFrames(rung, rec);
    const double level = tx::limitLevel(kGeometry, 1.0);
    for (float& x : frames.back().samples)
        x = static_cast<float>(x / level);
    Counts counts;
    compare(frames, rung, rec.seed, counts);
    CHECK(counts.certified_misses == 1);
    auto raw = tx::assembleMembers(frames, level, tx::ofdmBurstTaps(kGeometry));
    CHECK(tx::holdPeak(raw.samples, level) < 1.0);
}

ULTRA_TEST(placementMatchesTheStreamAcrossTheGrid) {
    for (const RungCode rung : kGridRungs)
        checkSeeds(rung, kLastSeed);
}

}  // namespace ultra::placement

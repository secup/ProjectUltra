#pragma once

// A wideband or narrowband burst of seeded OFDM members for the join and release tests: the
// rung's designed frame and clip, its band's taps, and thirteen members limited alone with their
// plain overlap-added sum.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "ofdm_frames.hpp"
#include "phy/ofdm.hpp"
#include "sync/chirp.hpp"
#include "tx/band_filter.hpp"
#include "tx/clip_rule.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_burst.hpp"

namespace ultra::tx {

inline constexpr double kBurstPeak = 0.5;
inline constexpr std::size_t kMembers = 3;

struct BurstCase {
    BuiltFrame frame;
    std::vector<std::vector<std::uint8_t>> airs;
    OfdmAirSettings settings;
    std::vector<float> taps;
};

inline std::optional<BurstCase> burstCase(const phy::OfdmGeometry& g, RungCode rung) {
    std::optional<BuiltFrame> frame = designFrame(g, rung);
    const std::optional<OfdmClip> clip = ofdmClip(g, rung);
    if (!frame || !clip) return std::nullopt;
    std::uint64_t state = 0x6275727374;  // "burst"
    std::vector<std::vector<std::uint8_t>> airs;
    airs.reserve(kMembers);
    for (std::size_t k = 0; k < kMembers; ++k)
        airs.push_back(seededAir(frame->air.size(), state));
    std::vector<float> taps =
        bandFilterTaps(ofdmBand(g, sync::ofdmChirp(g))).value_or(std::vector<float>{});
    return BurstCase{.frame = std::move(*frame),
                     .airs = std::move(airs),
                     .settings = {.peak = kBurstPeak,
                                  .control = {.clip_ratio = clip->clip_ratio,
                                              .iterations = kClipPasses,
                                              .unit_data_gain = true},
                                  .taps = {},
                                  .final_limit = clip->limit},
                     .taps = std::move(taps)};
}

// Thirteen wideband members, each limited alone, and their plain overlap-added sum with the spans
// where two members' audio overlaps.
struct Joined {
    std::vector<OfdmFrameOnAir> members;
    std::vector<float> summed;
    std::vector<SampleSpan> joins;
};

inline Joined thirteenMembers(const BurstCase& c, std::uint64_t seed) {
    constexpr std::size_t kJoined = 13;
    Joined out;
    std::uint64_t state = seed;
    for (std::size_t k = 0; k < kJoined; ++k)
        out.members.push_back(
            ofdmFrameOnAir(c.frame.tables, seededAir(c.frame.air.size(), state), c.settings));
    std::size_t at = out.members.front().frame_start;
    for (const OfdmFrameOnAir& m : out.members) {
        const std::size_t first = at - m.frame_start;
        if (out.summed.size() > first)
            out.joins.push_back({.start = first, .length = out.summed.size() - first});
        out.summed.resize(std::max(out.summed.size(), first + m.samples.size()), 0.0F);
        for (std::size_t n = 0; n < m.samples.size(); ++n)
            out.summed[first + n] += m.samples[n];
        at += m.frame_samples;
    }
    return out;
}

}  // namespace ultra::tx

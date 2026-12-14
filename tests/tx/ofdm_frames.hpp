#pragma once

// The tx OFDM tests' frames: phy's frame of a modulation on a geometry, its air bits a fixed
// pattern, and the clip they control it with.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/splitmix64.hpp"
#include "phy/ofdm.hpp"
#include "tx/band_filter.hpp"
#include "tx/clip_rule.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_peak.hpp"

namespace ultra::tx {

// A (clip ratio, final limit) pair.
struct Pair {
    double clip_ratio;
    double limit;
};

// `bytes` seeded air bytes, the state carried on.
inline std::vector<std::uint8_t> seededAir(std::size_t bytes, std::uint64_t& state) {
    std::vector<std::uint8_t> air(bytes);
    for (std::uint8_t& byte : air)
        byte = static_cast<std::uint8_t>(splitmix64Next(state) >> 56U);
    return air;
}

// The envelope peak of a peak-controlled frame's LTS (its first `lts` samples) alone through the
// band filter, the data zeroed: the clip rule's candidate screen (clip_rule.hpp).
inline double ltsAlonePeak(std::vector<float> controlled, std::size_t lts,
                           std::span<const float> taps) {
    std::fill(controlled.begin() + static_cast<std::ptrdiff_t>(lts), controlled.end(), 0.0F);
    return envelopePeak(filterBand(controlled, taps).samples);
}

inline constexpr OfdmPeakControl kClip{.clip_ratio = 1.4, .iterations = 4, .unit_data_gain = true};

// A frame of `modulation` on `geometry`, its air bits a fixed pattern, as phy builds it.
struct BuiltFrame {
    phy::OfdmTables tables;
    std::vector<std::uint8_t> air;
    std::vector<float> samples;
};

inline BuiltFrame builtFrame(const phy::OfdmGeometry& geometry, Modulation modulation) {
    constexpr std::size_t kAirBits = std::size_t{8} * 300;
    BuiltFrame out{
        .tables = phy::ofdmTables({.geometry = geometry,
                                   .modulation = modulation,
                                   .pilot_spacing = geometry == phy::kNarrowOfdm ? 6U : 8U,
                                   .air_bits = kAirBits}),
        .air = std::vector<std::uint8_t>(kAirBits / 8),
        .samples = {}};
    for (std::size_t i = 0; i < out.air.size(); ++i)
        out.air[i] = static_cast<std::uint8_t>(i * 37U + 11U);
    phy::ofdmModulate(out.tables, out.air, 0.1, out.samples);
    return out;
}

// The rung's frame at the design member length (kFrameDataCells data cells, the clip rule's
// measuring frame), its air bits zero (callers seed their own); nullopt off the OFDM rungs.
inline std::optional<BuiltFrame> designFrame(const phy::OfdmGeometry& geometry, RungCode code) {
    const Rung* rung = rungOfCode(code);
    if (rung == nullptr || rung->waveform != Waveform::Ofdm) return std::nullopt;
    const std::optional<phy::OfdmShape> shape =
        phy::ofdmShape(geometry, code,
                       kFrameDataCells * static_cast<std::size_t>(bitsPerSymbol(rung->modulation)));
    if (!shape) return std::nullopt;
    BuiltFrame out{.tables = phy::ofdmTables(*shape),
                   .air = std::vector<std::uint8_t>((shape->air_bits + 7) / 8),
                   .samples = {}};
    return out;
}

}  // namespace ultra::tx

#pragma once

// The tx OFDM tests' frames: phy's frame of a modulation on a geometry, its air bits a fixed
// pattern, and the clip they control it with.

#include <cstddef>
#include <cstdint>
#include <vector>

#include "phy/ofdm.hpp"
#include "tx/ofdm_peak.hpp"

namespace ultra::tx {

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

}  // namespace ultra::tx

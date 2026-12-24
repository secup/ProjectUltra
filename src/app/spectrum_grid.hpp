#pragma once

// The waterfall's bins and lines (docs/design/app.md, The waterfall).

#include <array>
#include <cstddef>

#include "base/units.hpp"

namespace ultra::app {

// Each transform sees 85 ms of audio, padded to twice that: the bins are closer together than the
// window resolves, so the levels between them follow a straight line.
inline constexpr std::size_t kSpectrumWindow = 4096;
inline constexpr std::size_t kSpectrumFft = 2 * kSpectrumWindow;
inline constexpr double kSpectrumBinHz = kSampleRateHz / static_cast<double>(kSpectrumFft);
inline constexpr double kSpectrumTopHz = 3000.0;
inline constexpr auto kSpectrumBins = static_cast<std::size_t>(kSpectrumTopHz / kSpectrumBinHz) + 1;
// Twenty lines a second, of three new transforms each.
inline constexpr std::size_t kSpectrumHop = 800;
inline constexpr std::size_t kSpectrumHopsPerLine = 3;
inline constexpr std::size_t kSpectrumLineSamples = kSpectrumHop * kSpectrumHopsPerLine;
inline constexpr double kSpectrumLinesPerSecond =
    kSampleRateHz / static_cast<double>(kSpectrumLineSamples);
// The transforms a line averages reach into the line before it. More would blur a chirp.
inline constexpr std::size_t kSpectrumAveraged = 2 * kSpectrumHopsPerLine;

// Bin k is centred on k * kSpectrumBinHz.
using SpectrumPowers = std::array<double, kSpectrumBins>;

}  // namespace ultra::app

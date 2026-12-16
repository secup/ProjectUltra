#include <cmath>
#include <cstddef>
#include <numbers>
#include <span>

#include "phy/ofdm.hpp"

namespace ultra::phy {

namespace {

// Ask the modulator which geometries it supports, including offline CP lengths.
// The smallest legal QPSK shape satisfies every non-geometry condition.
bool canModulateGeometry(const OfdmGeometry& geometry) {
    return canModulate(
        {.geometry = geometry, .modulation = Modulation::Qpsk, .pilot_spacing = 2, .air_bits = 1});
}

}  // namespace

bool taperOfdmEdges(const OfdmGeometry& geometry, OfdmTaper taper, std::span<float> samples,
                    OfdmEnds ends) {
    if (!canModulateGeometry(geometry) || taper.before > geometry.cp_samples ||
        taper.after > geometry.cp_samples - taper.before)
        return false;
    if (ends != OfdmEnds::Padded && ends != OfdmEnds::Trimmed) return false;
    const std::size_t overlap = taper.before + taper.after;
    const bool padded = ends == OfdmEnds::Padded;
    const std::size_t margins = padded ? overlap : 0;
    const std::size_t stride = symbolSamples(geometry);
    if (samples.size() <= margins || (samples.size() - margins) % stride != 0) return false;

    const auto train = samples.subspan(padded ? taper.before : 0, samples.size() - margins);
    for (std::size_t i = 0; i < overlap; ++i) {
        // One half-sample-centred weight per offset, shared by every boundary.
        const double sine = std::sin(std::numbers::pi * (static_cast<double>(i) + 0.5) /
                                     (2.0 * static_cast<double>(overlap)));
        const double rise = sine * sine;
        const bool before = i < taper.before;
        // Offsets in the old and new symbols. Extend the missing side by one FFT period.
        const std::size_t old = (before ? stride : geometry.cp_samples) + i - taper.before;
        const std::size_t next = (before ? geometry.fft_size : 0) + i - taper.before;
        if (padded || !before)
            samples[padded ? i : i - taper.before] = static_cast<float>(rise * train[next]);
        for (std::size_t join = stride; join < train.size(); join += stride) {
            // Each product rounds separately, just as when adding two cached members.
            const float left = static_cast<float>((1.0 - rise) * train[join - stride + old]);
            const float right = static_cast<float>(rise * train[join + next]);
            train[join + i - taper.before] = left + right;
        }
        if (padded || before)
            samples[train.size() + i - (padded ? 0 : taper.before)] =
                static_cast<float>((1.0 - rise) * train[train.size() - stride + old]);
    }
    return true;
}

}  // namespace ultra::phy

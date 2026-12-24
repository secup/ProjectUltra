#include "app/gui/waterfall_image.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace ultra::app::gui {

namespace {

constexpr std::array<std::array<float, 3>, 6> kStops{{
    {8, 12, 32},
    {12, 42, 98},
    {72, 84, 118},
    {134, 130, 118},
    {212, 186, 92},
    {255, 240, 150},
}};

}  // namespace

float brightnessOf(float level_db) {
    return std::clamp((level_db - kDarkestDb) / (kLightestDb - kDarkestDb), 0.0F, 1.0F);
}

Rgba levelColour(float level_db) {
    const float at = brightnessOf(level_db) * static_cast<float>(kStops.size() - 1);
    const auto below = std::min(static_cast<std::size_t>(at), kStops.size() - 2);
    const float part = at - static_cast<float>(below);
    Rgba colour{0, 0, 0, 255};
    for (std::size_t c = 0; c < 3; ++c)
        colour.at(c) = static_cast<std::uint8_t>(
            std::lround(std::lerp(kStops.at(below).at(c), kStops.at(below + 1).at(c), part)));
    return colour;
}

void paintRow(const Spectrum& spectrum, double line, std::span<Rgba> pixels) {
    const auto n = static_cast<std::uint64_t>(line);
    if (n + 1 >= spectrum.count() || n + Spectrum::kKept < spectrum.count()) {
        std::ranges::fill(pixels, levelColour(kDarkestDb));
        return;
    }
    const auto after = static_cast<float>(line - static_cast<double>(n));
    const SpectrumLine& nearer = spectrum.line(after < 0.5F ? n : n + 1);
    if (nearer.deaf) {
        std::ranges::fill(pixels, kDeafColour);
        return;
    }
    const auto levels_of = [&](std::uint64_t which) -> const SpectrumLevels& {
        return (spectrum.line(which).deaf ? nearer : spectrum.line(which)).levels;
    };
    const SpectrumLevels& above = levels_of(n);
    const SpectrumLevels& below = levels_of(n + 1);
    const float bins_per_pixel =
        static_cast<float>(kSpectrumBins - 1) / static_cast<float>(pixels.size());
    for (std::size_t x = 0; x < pixels.size(); ++x) {
        const float bin = (static_cast<float>(x) + 0.5F) * bins_per_pixel;
        const auto k = std::min(static_cast<std::size_t>(bin), kSpectrumBins - 2);
        const float right = bin - static_cast<float>(k);
        pixels[x] = levelColour(std::lerp(std::lerp(above.at(k), above.at(k + 1), right),
                                          std::lerp(below.at(k), below.at(k + 1), right), after));
    }
}

}  // namespace ultra::app::gui

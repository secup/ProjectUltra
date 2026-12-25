#include "app/gui/waterfall_image.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace ultra::app::gui {

float brightnessOf(float level_db) {
    return std::clamp((level_db - kDarkestDb) / (kLightestDb - kDarkestDb), 0.0F, 1.0F);
}

Rgba levelColour(float level_db) {
    return colourOf(brightnessOf(level_db));
}

Rgba sentLevelColour(float level_db) {
    return sentColourOf((level_db - kDarkestSentDb) / (kLightestSentDb - kDarkestSentDb));
}

void paintRow(const Spectrum& spectrum, double line, std::span<Rgba> pixels) {
    const auto n = static_cast<std::uint64_t>(line);
    if (n + 1 >= spectrum.count() || n + Spectrum::kKept < spectrum.count()) {
        std::ranges::fill(pixels, levelColour(kDarkestDb));
        return;
    }
    const auto after = static_cast<float>(line - static_cast<double>(n));
    const SpectrumLine& nearer = spectrum.line(after < 0.5F ? n : n + 1);
    if (nearer.sound == Sound::NotHeard) {
        std::ranges::fill(pixels, kDeafColour);
        return;
    }
    const auto levels_of = [&](std::uint64_t which) -> const SpectrumLevels& {
        return (spectrum.line(which).sound == nearer.sound ? spectrum.line(which) : nearer).levels;
    };
    const SpectrumLevels& above = levels_of(n);
    const SpectrumLevels& below = levels_of(n + 1);
    const auto colour = nearer.sound == Sound::Sent ? sentLevelColour : levelColour;
    const float bins_per_pixel =
        static_cast<float>(kSpectrumBins - 1) / static_cast<float>(pixels.size());
    for (std::size_t x = 0; x < pixels.size(); ++x) {
        const float bin = (static_cast<float>(x) + 0.5F) * bins_per_pixel;
        const auto k = std::min(static_cast<std::size_t>(bin), kSpectrumBins - 2);
        const float right = bin - static_cast<float>(k);
        pixels[x] = colour(std::lerp(std::lerp(above.at(k), above.at(k + 1), right),
                                     std::lerp(below.at(k), below.at(k + 1), right), after));
    }
}

}  // namespace ultra::app::gui

// The waterfall's pixels: a smooth picture of the spectrum's lines at any size.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "app/gui/waterfall_image.hpp"
#include "check.hpp"
#include "heard_signals.hpp"

namespace ultra::app::gui {

namespace {

double lightnessOf(const Rgba& colour) {
    return 0.2126 * colour[0] + 0.7152 * colour[1] + 0.0722 * colour[2];
}

}  // namespace

ULTRA_TEST(waterfallColoursGrowLighterWithTheLevel) {
    for (const auto colour : {colourOf, sentColourOf})
        for (int step = 1; step <= 36; ++step)
            CHECK(lightnessOf(colour(static_cast<float>(step) / 36.0F)) >
                  lightnessOf(colour(static_cast<float>(step - 1) / 36.0F)));
    CHECK(levelColour(-50.0F) == levelColour(kDarkestDb));
    CHECK(levelColour(90.0F) == levelColour(kLightestDb));
    CHECK(sentLevelColour(kDarkestSentDb) == sentColourOf(0.0F));
    CHECK(sentLevelColour(kLightestSentDb) == sentColourOf(1.0F));
}

// A carrier's row at one and at two pixels a point: lightest where the carrier is, and no steps.
ULTRA_TEST(waterfallRowIsSmoothAtAnyWidth) {
    std::vector<float> audio = noiseOf(2.0, 0.01);
    addTone(audio, 1000.0, 0.01);
    Spectrum spectrum(Band::Wide);
    hear(spectrum, audio);
    for (const std::size_t width : {600U, 1150U, 2300U}) {
        std::vector<Rgba> row(width);
        paintRow(spectrum, static_cast<double>(spectrum.count()) - 2.5, row);
        const auto lightest = std::ranges::max_element(row, {}, lightnessOf) - row.begin();
        CHECK_NEAR(
            (static_cast<double>(lightest) + 0.5) * kSpectrumTopHz / static_cast<double>(width),
            1000.0, 1.5 * kSpectrumBinHz);
        // Coarse bins drawn as blocks would leave pairs of neighbours alike on the carrier's side.
        if (width != 2300) continue;
        std::size_t alike = 0;
        for (std::size_t x = static_cast<std::size_t>(lightest) - 12;
             x + 4 < static_cast<std::size_t>(lightest); ++x)
            alike += row[x] == row[x + 1] ? 1 : 0;
        CHECK(alike == 0);
    }
}

ULTRA_TEST(waterfallRowShowsWhatWasNotHeardAndWhatIsNotThere) {
    Spectrum spectrum(Band::Wide);
    hear(spectrum, noiseOf(1.0, 0.01));
    hear(spectrum, noiseOf(1.0, 0.01, 2), Sound::NotHeard);
    std::vector<Rgba> row(300);
    paintRow(spectrum, static_cast<double>(spectrum.count()) - 1.5, row);
    CHECK(std::ranges::count(row, kDeafColour) == 300);
    paintRow(spectrum, 3.0, row);
    CHECK(std::ranges::count(row, kDeafColour) == 0);
    paintRow(spectrum, static_cast<double>(spectrum.count()), row);
    CHECK(std::ranges::count(row, levelColour(kDarkestDb)) == 300);
}

}  // namespace ultra::app::gui

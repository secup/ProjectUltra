// The constellation's pixels: the density's clouds at any size, with no trace of its cells.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <span>
#include <vector>

#include "app/gui/constellation_image.hpp"
#include "app/received_constellation.hpp"
#include "check.hpp"

namespace ultra::app::gui {

namespace {

constexpr std::size_t kCells = ReceivedConstellation::kSide;

// The narrowest dot a density has, at a place between its cells.
std::vector<float> dotAt(double x, double y) {
    constexpr double kSigma = 1.25;
    std::vector<float> density(kCells * kCells);
    for (std::size_t row = 0; row < kCells; ++row)
        for (std::size_t column = 0; column < kCells; ++column) {
            const double away = std::hypot(static_cast<double>(column) + 0.5 - x,
                                           static_cast<double>(row) + 0.5 - y) /
                                kSigma;
            density[row * kCells + column] = static_cast<float>(std::exp(-0.5 * away * away));
        }
    return density;
}

int sumOf(const Rgba& colour) {
    return colour[0] + colour[1] + colour[2];
}

}  // namespace

ULTRA_TEST(constellationDotStandsWhereItIsAtAnySize) {
    ConstellationImage image;
    const std::vector<float> density = dotAt(60.3, 200.6);
    for (const std::size_t side : {112U, 228U, 456U, 900U}) {
        image.paint(density, side);
        const std::span<const Rgba> pixels = image.pixels();
        CHECK(pixels.size() == side * side);
        double weight = 0.0;
        double x = 0.0;
        double y = 0.0;
        for (std::size_t k = 0; k < pixels.size(); ++k) {
            const double light = sumOf(pixels[k]) - sumOf(colourOf(0.0F));
            weight += light;
            const std::size_t row = k / side;
            x += light * (static_cast<double>(k - row * side) + 0.5);
            y += light * (static_cast<double>(row) + 0.5);
        }
        const double cells_per_pixel = static_cast<double>(kCells) / static_cast<double>(side);
        CHECK_NEAR(x / weight * cells_per_pixel, 60.3, 0.1);
        CHECK_NEAR(y / weight * cells_per_pixel, 200.6, 0.1);
        CHECK(pixels.front() == colourOf(0.0F));
    }
}

// Several pixels to a cell: a cell drawn as a block would leave its pixels alike, and a straight
// line between cells a kink at each. The dot's flank rises evenly instead.
ULTRA_TEST(constellationDotShowsNoCells) {
    constexpr std::size_t kPixelsPerCell = 4;
    constexpr std::size_t kWide = kCells * kPixelsPerCell;
    ConstellationImage image;
    image.paint(dotAt(128.5, 128.5), kWide);
    const std::span<const Rgba> pixels = image.pixels();
    const std::span<const Rgba> row = pixels.subspan((128 * kPixelsPerCell + 2) * kWide, kWide);
    const std::size_t middle = 128 * kPixelsPerCell + 2;
    int steepest_change = 0;
    for (std::size_t x = middle - 16; x < middle; ++x) {
        const int before = sumOf(row[x]) - sumOf(row[x - 1]);
        const int after = sumOf(row[x + 1]) - sumOf(row[x]);
        steepest_change = std::max(steepest_change, std::abs(after - before));
    }
    const int whole = sumOf(row[middle]) - sumOf(colourOf(0.0F));
    CHECK(whole > 300);
    CHECK(steepest_change < whole / 10);
}

ULTRA_TEST(constellationOfNothingIsDark) {
    ConstellationImage image;
    const std::vector<float> nothing(kCells * kCells);
    image.paint(nothing, 130);
    CHECK(std::ranges::all_of(image.pixels(), [](const Rgba& p) { return p == colourOf(0.0F); }));
}

// A ring is as light wherever its centre falls between the pixels, and one past the edge is cut.
ULTRA_TEST(constellationRingIsWholeWhereverItFalls) {
    constexpr std::size_t kPixels = 130;
    constexpr float kRadius = 3.0F;
    ConstellationImage image;
    const std::vector<float> nothing(kCells * kCells);
    const auto light_of = [&](float x, float y) {
        image.paint(nothing, kPixels);
        image.ring(x, y, kRadius, 1.0F);
        double light = 0.0;
        for (const Rgba& pixel : image.pixels())
            light += sumOf(pixel) - sumOf(colourOf(0.0F));
        return light;
    };
    const double whole = light_of(60.5F, 60.5F);
    CHECK(whole > 0.0);
    for (const float part : {0.1F, 0.25F, 0.4F, 0.5F, 0.7F})
        CHECK_NEAR(light_of(60.0F + part, 60.8F - part) / whole, 1.0, 0.05);
    CHECK_NEAR(light_of(0.0F, 60.5F) / whole, 0.5, 0.05);
    CHECK_NEAR(light_of(130.0F, 130.0F) / whole, 0.25, 0.05);
}

}  // namespace ultra::app::gui

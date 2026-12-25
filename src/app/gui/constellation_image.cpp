#include "app/gui/constellation_image.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "app/received_constellation.hpp"

namespace ultra::app::gui {

namespace {

constexpr std::size_t kCells = ReceivedConstellation::kSide;
// Finer than the steps of an 8-bit screen over the whole map.
constexpr std::size_t kColours = 2048;

}  // namespace

ConstellationImage::ConstellationImage() : colours_(kColours) {
    for (std::size_t k = 0; k < kColours; ++k)
        colours_[k] = colourOf(static_cast<float>(k) / static_cast<float>(kColours - 1));
}

// Between the cells runs a cubic B-spline: it has no corner at any cell, at any size, where a
// straight line between them would show the grid once a cell is wider than a pixel.
void ConstellationImage::plan(std::size_t side) {
    if (blends_.size() == side) return;
    blends_.resize(side);
    across_.resize(kCells * side);
    row_.resize(side);
    pixels_.resize(side * side);
    const double cells_per_pixel = static_cast<double>(kCells) / static_cast<double>(side);
    for (std::size_t x = 0; x < side; ++x) {
        const double at = (static_cast<double>(x) + 0.5) * cells_per_pixel - 0.5;
        const double cell = std::floor(at);
        const auto t = static_cast<float>(at - cell);
        const float u = 1.0F - t;
        Blend& blend = blends_[x];
        blend.weight = {u * u * u / 6.0F, (3.0F * t * t * t - 6.0F * t * t + 4.0F) / 6.0F,
                        (3.0F * u * u * u - 6.0F * u * u + 4.0F) / 6.0F, t * t * t / 6.0F};
        for (std::size_t k = 0; k < blend.cell.size(); ++k)
            blend.cell.at(k) = static_cast<std::size_t>(std::clamp(
                cell - 1.0 + static_cast<double>(k), 0.0, static_cast<double>(kCells - 1)));
    }
}

void ConstellationImage::paint(std::span<const float> density, std::size_t side) {
    plan(side);
    for (std::size_t row = 0; row < kCells; ++row) {
        const std::span<const float> cells = density.subspan(row * kCells, kCells);
        float* const out = &across_[row * side];
        for (std::size_t x = 0; x < side; ++x) {
            const auto& [cell, weight] = blends_[x];
            out[x] = weight[0] * cells[cell[0]] + weight[1] * cells[cell[1]] +
                     weight[2] * cells[cell[2]] + weight[3] * cells[cell[3]];
        }
    }
    for (std::size_t y = 0; y < side; ++y) {
        std::ranges::fill(row_, 0.0F);
        for (std::size_t k = 0; k < 4; ++k) {
            const float weight = blends_[y].weight.at(k);
            const float* const in = &across_[blends_[y].cell.at(k) * side];
            for (std::size_t x = 0; x < side; ++x)
                row_[x] += weight * in[x];
        }
        // The square root lifts a cloud's edge out of the dark, where its outliers lie.
        for (std::size_t x = 0; x < side; ++x)
            pixels_[y * side + x] = colours_[static_cast<std::size_t>(
                std::sqrt(std::clamp(row_[x], 0.0F, 1.0F)) * static_cast<float>(kColours - 1))];
    }
}

void ConstellationImage::ring(float x, float y, float radius, float width) {
    constexpr Rgba kLight{235, 240, 245, 255};
    constexpr float kOpacity = 0.6F;
    const auto side = static_cast<std::ptrdiff_t>(blends_.size());
    const float reach = radius + width / 2.0F + 1.0F;
    const auto from = [reach](float at) {
        return std::max(static_cast<std::ptrdiff_t>(at - reach), std::ptrdiff_t{0});
    };
    const auto to = [reach, side](float at) {
        return std::min(static_cast<std::ptrdiff_t>(at + reach) + 1, side);
    };
    for (std::ptrdiff_t row = from(y); row < to(y); ++row)
        for (std::ptrdiff_t column = from(x); column < to(x); ++column) {
            const float away = std::hypot(static_cast<float>(column) + 0.5F - x,
                                          static_cast<float>(row) + 0.5F - y);
            // How much of the pixel the ring covers.
            const float covered =
                std::clamp(width / 2.0F + 0.5F - std::abs(away - radius), 0.0F, 1.0F);
            Rgba& pixel = pixels_[static_cast<std::size_t>(row * side + column)];
            for (std::size_t c = 0; c < 3; ++c)
                pixel.at(c) = static_cast<std::uint8_t>(
                    std::lround(std::lerp(static_cast<float>(pixel.at(c)),
                                          static_cast<float>(kLight.at(c)), kOpacity * covered)));
        }
}

}  // namespace ultra::app::gui

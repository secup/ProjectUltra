#include "app/gui/frame.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>

namespace ultra::app::gui {

namespace {

constexpr int kAcross = 24;
constexpr int kDown = 18;
// Of 255. The window's darkest ground is 23 away from black, and 10 from its panels.
constexpr double kVisible = 6.0;

using Colour = std::array<double, 3>;

Colour meanOf(const Frame& frame, int column, int row) {
    const int left = frame.width * column / kAcross;
    const int right = frame.width * (column + 1) / kAcross;
    const int top = frame.height * row / kDown;
    const int bottom = frame.height * (row + 1) / kDown;
    Colour sum{};
    for (int y = top; y < bottom; ++y)
        for (int x = left; x < right; ++x) {
            const std::uint32_t pixel =
                frame.pixels[(static_cast<std::size_t>(y) * static_cast<std::size_t>(frame.width)) +
                             static_cast<std::size_t>(x)];
            for (std::size_t c = 0; c < sum.size(); ++c)
                sum[c] += static_cast<double>((pixel >> (8 * c)) & 0xFFU);
        }
    const double count = std::max(1, (right - left) * (bottom - top));
    for (double& channel : sum)
        channel /= count;
    return sum;
}

}  // namespace

bool mayStayBlack(std::string_view renderer) {
    return renderer == "direct3d";
}

bool isOneColour(const Frame& frame) {
    return std::ranges::adjacent_find(frame.pixels, std::ranges::not_equal_to{}) ==
           frame.pixels.end();
}

double differingShare(const Frame& one, const Frame& other) {
    if (one.width != other.width || one.height != other.height) return 1.0;
    int differing = 0;
    for (int row = 0; row < kDown; ++row)
        for (int column = 0; column < kAcross; ++column) {
            const Colour a = meanOf(one, column, row);
            const Colour b = meanOf(other, column, row);
            double most = 0.0;
            for (std::size_t c = 0; c < a.size(); ++c)
                most = std::max(most, std::abs(a[c] - b[c]));
            if (most > kVisible) ++differing;
        }
    return static_cast<double>(differing) / (kAcross * kDown);
}

}  // namespace ultra::app::gui

#include "app/gui/constellation_image.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <numbers>

namespace ultra::app::gui {

namespace {

// The light of a fresh dot against that which is half of full: a dot alone shows well, and many on
// one place come ever closer to full without reaching it.
constexpr float kHalfLight = 0.55F;
// Newer dots that would cover this part of the square, side by side, dim the older ones by e.
constexpr double kCrowd = 0.05;
constexpr Rgba kDots{190, 225, 255, 255};

// Less than one step of an 8-bit screen, even against the dots over it.
constexpr double kUnseen = 1.0 / 256.0;

// The part of a pixel that lies inside a disc's edge, `inside` it by that many pixels.
float covered(float inside) {
    return std::clamp(inside + 0.5F, 0.0F, 1.0F);
}

Rgba between(const Rgba& from, const Rgba& to, float part) {
    Rgba colour{0, 0, 0, 255};
    for (std::size_t c = 0; c < 3; ++c) {
        const auto start = static_cast<float>(from.at(c));
        colour.at(c) = static_cast<std::uint8_t>(
            std::lround(start + part * (static_cast<float>(to.at(c)) - start)));
    }
    return colour;
}

}  // namespace

// A point outside the square is left out, and a dot across its edge is cut there.
void ConstellationImage::addDots(const engine::MemberPoints& member, float light, const Dot& dot,
                                 std::vector<float>& onto) {
    const double middle = static_cast<double>(dot.side) / 2.0;
    const auto last = static_cast<std::ptrdiff_t>(dot.side) - 1;
    const float reach = dot.radius + 0.5F;
    for (const engine::ReceivedPoint& point : member.points()) {
        const double x = middle + static_cast<double>(point.i) * dot.pixels_per_unit;
        const double y = middle - static_cast<double>(point.q) * dot.pixels_per_unit;
        const double end = 2.0 * middle;
        if (!(x >= 0.0 && x < end && y >= 0.0 && y < end)) continue;
        const auto at_x = static_cast<float>(x);
        const auto at_y = static_cast<float>(y);
        // Pixel p's centre stands at p + 1/2.
        const auto from = [&](float at) {
            return std::max(static_cast<std::ptrdiff_t>(at + 0.5F - reach), std::ptrdiff_t{0});
        };
        const auto to = [&](float at) {
            return std::min(static_cast<std::ptrdiff_t>(at - 0.5F + reach), last);
        };
        for (std::ptrdiff_t row = from(at_y); row <= to(at_y); ++row) {
            float* const cells = &onto[static_cast<std::size_t>(row) * dot.side];
            const float down = static_cast<float>(row) + 0.5F - at_y;
            for (std::ptrdiff_t column = from(at_x); column <= to(at_x); ++column) {
                const float across = static_cast<float>(column) + 0.5F - at_x;
                cells[column] +=
                    light * covered(dot.radius - std::sqrt(across * across + down * down));
            }
        }
    }
}

void ConstellationImage::lightMembers(const ReceivedConstellation& received, const Dot& dot) {
    const std::deque<ReceivedConstellation::Member>& members = received.members();
    const double area = std::numbers::pi * static_cast<double>(dot.radius * dot.radius);
    const double crowd = kCrowd * static_cast<double>(dot.side * dot.side) / area;
    member_light_.resize(members.size());
    double newer = 0.0;
    for (std::size_t k = members.size(); k-- > 0;) {
        member_light_[k] = received.strength(members[k]) * std::exp(-newer / crowd);
        newer += received.risenBy(members[k]) * static_cast<double>(members[k].received.count);
    }
}

float ConstellationImage::settle(const ReceivedConstellation& received, const Dot& dot) {
    Settled now{.side = dot.side, .radius = dot.radius};
    const std::deque<ReceivedConstellation::Member>& members = received.members();
    std::size_t count = 0;
    while (count < members.size() && received.risen(members[count]))
        ++count;
    if (count == 0) return 0.0F;
    now.first = members.front().number;
    now.past = members[count - 1].number + 1;
    const double brightest = member_light_[count - 1];
    if (now != settled_) {
        settled_ = now;
        settled_light_.assign(dot.side * dot.side, 0.0F);
        for (std::size_t k = 0; k < count; ++k)
            if (const double light = member_light_[k] / brightest; light >= kUnseen)
                addDots(members[k].received, static_cast<float>(light), dot, settled_light_);
    }
    return static_cast<float>(brightest);
}

void ConstellationImage::paint(const ReceivedConstellation& received, std::size_t side,
                               float dot_radius) {
    const Dot dot{.side = side,
                  .pixels_per_unit = static_cast<double>(side) / (2.0 * received.reach()),
                  .radius = dot_radius};
    lightMembers(received, dot);
    const float brightest = settle(received, dot);
    light_.assign(side * side, 0.0F);
    if (brightest > 0.0F)
        for (std::size_t p = 0; p < light_.size(); ++p)
            light_[p] = brightest * settled_light_[p];
    for (std::size_t k = 0; k < member_light_.size(); ++k)
        if (const ReceivedConstellation::Member& member = received.members()[k];
            !received.risen(member))
            addDots(member.received, static_cast<float>(member_light_[k]), dot, light_);
    const Rgba ground = colourOf(0.0F);
    side_ = side;
    pixels_.resize(side * side);
    for (std::size_t p = 0; p < light_.size(); ++p)
        pixels_[p] = between(ground, kDots, light_[p] / (light_[p] + kHalfLight));
}

void ConstellationImage::ring(float x, float y, float radius, float width) {
    constexpr Rgba kRing{255, 214, 110, 255};  // no dot has it
    constexpr float kOpacity = 0.6F;
    const auto side = static_cast<std::ptrdiff_t>(side_);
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
            Rgba& pixel = pixels_[static_cast<std::size_t>(row * side + column)];
            pixel =
                between(pixel, kRing, kOpacity * covered(width / 2.0F - std::abs(away - radius)));
        }
}

}  // namespace ultra::app::gui

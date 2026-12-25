// The constellation's pixels: each received point a round dot where it belongs, at any size.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "app/gui/constellation_image.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "made_member.hpp"

namespace ultra::app::gui {

namespace {

constexpr float kDot = 0.85F;  // as the window draws it, at one pixel a point

int lightOf(const Rgba& colour) {
    const Rgba dark = colourOf(0.0F);
    return colour[0] + colour[1] + colour[2] - dark[0] - dark[1] - dark[2];
}

// A member of these points alone, come up fully.
ReceivedConstellation showing(const std::vector<dsp::Complex>& points) {
    engine::MemberPoints member = memberOf(Modulation::Qpsk, -30.0, kMember);
    member.count = points.size();
    for (std::size_t k = 0; k < points.size(); ++k)
        member.cells.at(k) = {.i = points[k].real(), .q = points[k].imag(), .noise = 0.0F};
    ReceivedConstellation received;
    received.add(member, kMember);
    received.advance(kMember + samplesFromMs(300));
    return received;
}

struct Spot {
    double light = 0.0;
    double x = 0.0;  // its centre, in pixels
    double y = 0.0;
    std::size_t pixels = 0;  // that it touches
};

ConstellationImage imageOf(const ReceivedConstellation& received, std::size_t side,
                           float dot_radius = kDot) {
    ConstellationImage image;
    image.paint(received, side, dot_radius);
    return image;
}

Spot spotOn(const ConstellationImage& image, std::size_t side) {
    Spot spot;
    for (std::size_t row = 0; row < side; ++row)
        for (std::size_t column = 0; column < side; ++column) {
            const double light = lightOf(image.pixels()[row * side + column]);
            if (light == 0.0) continue;
            spot.light += light;
            spot.x += light * (static_cast<double>(column) + 0.5);
            spot.y += light * (static_cast<double>(row) + 0.5);
            ++spot.pixels;
        }
    spot.x /= std::max(spot.light, 1.0);
    spot.y /= std::max(spot.light, 1.0);
    return spot;
}

}  // namespace

ULTRA_TEST(aConstellationsDotStandsOnItsValueAtAnySize) {
    for (const dsp::Complex point : {dsp::Complex(0.7071F, 0.7071F), dsp::Complex(-0.311F, 0.877F),
                                     dsp::Complex(1.303F, -0.519F), dsp::Complex(0.0F, 0.0F)})
        for (const std::size_t side : {128U, 228U, 456U, 901U}) {
            const ReceivedConstellation received = showing({point});
            const float radius = side > 300 ? 2.0F * kDot : kDot;
            const Spot spot = spotOn(imageOf(received, side, radius), side);
            const double half = static_cast<double>(side) / 2.0;
            const double per_unit = half / received.reach();
            CHECK_NEAR(spot.x, half + double{point.real()} * per_unit, 0.25);
            CHECK_NEAR(spot.y, half - double{point.imag()} * per_unit, 0.25);
            // Crisp: nothing past its edge but the pixels that lie across it.
            CHECK(spot.pixels > 0 && spot.pixels <= (radius < 1.0F ? 9U : 21U));
        }
}

ULTRA_TEST(aPointOutsideTheSquareIsLeftOut) {
    const auto reach = static_cast<float>(showing({{0.0F, 0.0F}}).reach());
    const float nan = std::nanf("");
    for (const dsp::Complex point :
         {dsp::Complex(1.01F * reach, 0.0F), dsp::Complex(0.0F, -1.01F * reach),
          dsp::Complex(-1e30F, 1e30F), dsp::Complex(nan, 0.0F)})
        CHECK(spotOn(imageOf(showing({point}), 228), 228).pixels == 0);
    // One inside stays though its dot is cut.
    const Spot spot = spotOn(imageOf(showing({{0.9999F * reach, 0.0F}}), 228), 228);
    CHECK(spot.pixels > 0 && spot.x > 226.0);
}

ULTRA_TEST(dotsOnOnePlaceGrowBrighterAndNeverFlat) {
    const auto light_of = [](std::size_t dots) {
        constexpr std::size_t kPixels = 229;
        const ConstellationImage image = imageOf(showing(std::vector<dsp::Complex>(dots)), kPixels);
        return lightOf(image.pixels()[kPixels / 2 * kPixels + kPixels / 2]);
    };
    int before = 0;
    for (const std::size_t dots : {1U, 2U, 5U, 20U}) {
        CHECK(light_of(dots) > before);
        before = light_of(dots);
    }
    CHECK(light_of(1) > before / 2);  // one alone shows well
}

// Along the lines midway between the ideal points there is next to nothing.
ULTRA_TEST(aClean64QamMemberShowsItsClustersApart) {
    constexpr std::size_t kPixels = 228;
    ReceivedConstellation received;
    received.add(memberOf(Modulation::Qam64, -28.0, kMember), kMember);
    received.advance(kMember + samplesFromMs(300));
    const ConstellationImage image = imageOf(received, kPixels);
    const auto light_at = [&](double i, double q) {
        const double half = static_cast<double>(kPixels) / 2.0;
        const auto column = static_cast<std::size_t>(half + i * half / received.reach());
        const auto row = static_cast<std::size_t>(half - q * half / received.reach());
        return lightOf(image.pixels()[row * kPixels + column]);
    };
    const double step = 1.0 / std::sqrt(42.0);  // half the points' spacing
    double on = 0.0;
    double between = 0.0;
    for (int i = -7; i <= 7; i += 2)
        for (int q = -7; q <= 7; q += 2) {
            on += light_at(i * step, q * step) / 64.0;
            if (i < 7) between += light_at((i + 1) * step, q * step) / 56.0;
        }
    CHECK(on > 100.0 && between < on / 20.0);
}

// Members come and fade, looked at by one image all along and by a new one each time.
ULTRA_TEST(aConstellationLooksTheSameWhateverWasPaintedBefore) {
    ReceivedConstellation received;
    ConstellationImage watching;
    SampleTime now = 0;
    for (int member = 1; member <= 5; ++member) {
        now = member * kMember;
        received.add(memberOf(Modulation::Qam16, -15.0 - member, now), now);
        for (int look = 0; look < 12; ++look) {
            now += samplesFromMs(100);
            received.advance(now);
            watching.paint(received, 200, kDot);
            CHECK(std::ranges::equal(watching.pixels(), imageOf(received, 200).pixels()));
        }
    }
    CHECK(received.members().size() == 5);
}

// However long a burst, its square stays about as full as one dense member's; sparse members all
// stay to be seen.
ULTRA_TEST(aLongBurstsDotsDoNotRunTogether) {
    constexpr std::size_t kMembers = 8;
    for (const Modulation modulation : {Modulation::Qam16, Modulation::Qam32, Modulation::Qam64})
        for (const std::size_t side : {200U, 400U}) {
            const float radius = kDot * static_cast<float>(side) / 200.0F;
            const auto light_after = [&](std::size_t members, std::size_t points) {
                ReceivedConstellation received;
                for (std::size_t k = 1; k <= members; ++k) {
                    const auto end = static_cast<SampleTime>(k) * kMember;
                    // Another noise in each: its points begin elsewhere in the made ones.
                    engine::MemberPoints member = memberOf(modulation, -16.0, end);
                    std::ranges::rotate(member.cells, member.cells.begin() + 97 * k);
                    member.count = points;
                    received.add(member, end);
                    received.advance(end + samplesFromMs(300));
                }
                return spotOn(imageOf(received, side, radius), side).light;
            };
            const std::size_t dense = engine::MemberPoints{}.cells.size();
            CHECK(light_after(kMembers, dense) < 1.2 * light_after(1, dense));
            CHECK(light_after(kMembers, 60) > 1.8 * light_after(1, 60));
        }
}

// A ring is as light wherever its centre falls between the pixels, and one past the edge is cut.
ULTRA_TEST(constellationRingIsWholeWhereverItFalls) {
    constexpr std::size_t kPixels = 130;
    constexpr float kRadius = 3.0F;
    ConstellationImage image;
    const ReceivedConstellation nothing;
    const auto light_of = [&](float x, float y) {
        image.paint(nothing, kPixels, kDot);
        image.ring(x, y, kRadius, 1.0F);
        double light = 0.0;
        for (const Rgba& pixel : image.pixels())
            light += lightOf(pixel);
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

// Whether two frames show the same: the check of the window on the screen rests on it.

#include <algorithm>
#include <cstddef>
#include <cstdint>

#include "app/gui/frame.hpp"
#include "check.hpp"

namespace ultra::app::gui {

namespace {

constexpr std::uint32_t kGround = 0xFF171A1F;  // the window's, its darkest
constexpr std::uint32_t kPanel = 0xFF21242B;
constexpr std::uint32_t kText = 0xFFE6EBF0;

// A panel in the middle, thin text lines on it.
Frame windowLike() {
    Frame frame{.width = 480, .height = 360, .pixels = {}};
    for (int y = 0; y < frame.height; ++y)
        for (int x = 0; x < frame.width; ++x) {
            const bool panel = x >= 120 && x < 360 && y >= 90 && y < 270;
            frame.pixels.push_back(!panel ? kGround : y % 20 == 0 ? kText : kPanel);
        }
    return frame;
}

Frame filled(std::uint32_t colour) {
    Frame frame = windowLike();
    std::ranges::fill(frame.pixels, colour);
    return frame;
}

}  // namespace

ULTRA_TEST(onlyDirect3D9MayStayBlack) {
    CHECK(mayStayBlack("direct3d"));
    for (const char* renderer : {"direct3d11", "direct3d12", "opengl", "metal", "software", ""})
        CHECK(!mayStayBlack(renderer));
}

ULTRA_TEST(aFrameShowsTheSameAsItself) {
    const Frame frame = windowLike();
    CHECK(!isOneColour(frame));
    CHECK(differingShare(frame, frame) == 0.0);
}

ULTRA_TEST(aBlackWindowIsNoPicture) {
    const Frame black = filled(0xFF000000);
    CHECK(isOneColour(black));
    CHECK(differingShare(black, windowLike()) == 1.0);
}

// The ground alone is there, and nothing on it.
ULTRA_TEST(aMissingPanelIsSeen) {
    CHECK_NEAR(differingShare(filled(kGround), windowLike()), 0.25, 0.01);
}

// A letter drawn a little softer moves no area.
ULTRA_TEST(anEdgeDrawnOtherwiseIsNoDifference) {
    Frame soft = windowLike();
    std::ranges::replace(soft.pixels, kText, 0xFFB0B4B8U);
    CHECK(differingShare(soft, windowLike()) == 0.0);
}

ULTRA_TEST(redForBlueIsSeen) {
    const Frame swapped = filled(0xFF2050A0);
    CHECK(differingShare(swapped, filled(0xFFA05020)) == 1.0);
}

ULTRA_TEST(framesOfTwoSizesAreNotTheSame) {
    Frame narrow = windowLike();
    narrow.width -= 1;
    narrow.pixels.resize(static_cast<std::size_t>(narrow.width) *
                         static_cast<std::size_t>(narrow.height));
    CHECK(differingShare(narrow, windowLike()) == 1.0);
}

}  // namespace ultra::app::gui

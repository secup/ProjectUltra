#include "app/gui/constellation_panel.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <imgui.h>
#include <sstream>
#include <string>

#include "app/gui/style.hpp"

namespace ultra::app::gui {

namespace {

// 1.7 pixels across at the usual size: the smallest that is round and well seen.
constexpr float kDotRadius = 0.053F;

// `none`'s lines, each centred.
void drawNone(ImDrawList& list, const std::string& none, const ImVec2& corner, float side) {
    ImFont& font = *ImGui::GetFont();
    const float height = em(0.85F);
    float y = corner.y + (side - font.CalcTextSizeA(height, side, 0.0F, none.c_str()).y) / 2.0F;
    std::istringstream lines(none);
    for (std::string line; std::getline(lines, line); y += height) {
        const float width = font.CalcTextSizeA(height, side, 0.0F, line.c_str()).x;
        list.AddText(&font, height, {std::round(corner.x + (side - width) / 2.0F), std::round(y)},
                     ImGui::GetColorU32(colour::kQuiet), line.c_str());
    }
}

void drawAxes(ImDrawList& list, const ImVec2& corner, float side) {
    const float x = std::round(corner.x + side / 2.0F);
    const float y = std::round(corner.y + side / 2.0F);
    list.AddRectFilled({x, corner.y}, {x + 1.0F, corner.y + side}, colour::kPictureGrid);
    list.AddRectFilled({corner.x, y}, {corner.x + side, y + 1.0F}, colour::kPictureGrid);
}

// Where the symbols would lie without noise. A small square holds as many points as a large one:
// at a 64th of it a ring stays within a seventh of the densest points' spacing.
void markIdeal(ConstellationImage& image, const ReceivedConstellation& received, float pixels,
               float per_point) {
    const auto per_unit = static_cast<float>(pixels / (2.0 * received.reach()));
    const float radius = std::min(em(0.24F) * per_point, pixels / 64.0F);
    const float width = std::max(1.0F, em(0.06F) * per_point);
    for (const dsp::Complex point : received.ideal().points)
        image.ring(pixels / 2.0F + point.real() * per_unit, pixels / 2.0F - point.imag() * per_unit,
                   radius, width);
}

}  // namespace

void ConstellationPanel::draw(const ReceivedConstellation& received, const std::string& none,
                              float side, SDL_Renderer* renderer) {
    const ImVec2 per_point = ImGui::GetIO().DisplayFramebufferScale;
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const ImVec2 corner{wholePixels(at.x, per_point.x), wholePixels(at.y, per_point.y)};
    const ImVec2 end{corner.x + side, corner.y + side};
    ImGui::Dummy({side, side});
    ImDrawList& list = *ImGui::GetWindowDrawList();
    list.AddRectFilled(corner, end, colour::kPictureBack);
    if (received.latest() == nullptr) {
        drawNone(list, none, corner, side);
        return;
    }
    const int pixels = static_cast<int>(std::lround(side * per_point.x));
    if (!texture_ || pixels != pixels_) {
        texture_ = makeTexture(renderer, pixels, pixels);
        pixels_ = pixels;
    }
    if (texture_) {
        image_.paint(received, static_cast<std::size_t>(pixels), em(kDotRadius) * per_point.x);
        markIdeal(image_, received, static_cast<float>(pixels), per_point.x);
        paintRows(*texture_, 0, pixels, image_.pixels());
        list.AddImage(reinterpret_cast<ImTextureID>(texture_.get()), corner, end);
    }
    drawAxes(list, corner, side);
}

}  // namespace ultra::app::gui

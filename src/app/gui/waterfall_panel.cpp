#include "app/gui/waterfall_panel.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <imgui.h>
#include <string>

#include "app/gui/style.hpp"

namespace ultra::app::gui {

namespace {

// How fast the waterfall moves, in text heights: 12 pixels a second at the usual size, so that a
// burst and its answer are seen together.
constexpr float kEmPerSecond = 0.75F;

constexpr ImU32 kEdge = IM_COL32(235, 240, 245, 150);
constexpr ImU32 kTrace = IM_COL32(150, 200, 245, 255);
constexpr ImU32 kSentTrace = IM_COL32(255, 150, 20, 255);

// The room the picture has, and where a frequency falls in it.
struct Plot {
    ImVec2 corner;
    float width;
    float middle;  // the spectrum over it, the waterfall under
    float bottom;

    float x(double hz) const { return corner.x + static_cast<float>(hz / kSpectrumTopHz) * width; }
    // One point wide on whole pixels, never blurred over two.
    void upright(ImDrawList& list, double hz, ImU32 colour) const {
        const float at = std::round(x(hz));
        list.AddRectFilled({at, corner.y}, {at + 1.0F, bottom}, colour);
    }
};

// Taller than the colours: a carrier's strength past the lightest shows here.
constexpr float kTraceDb = 55.0F;

void drawTrace(ImDrawList& list, const Plot& plot, const Spectrum& spectrum) {
    const bool sent = spectrum.newest() == Sound::Sent;
    const float lowest = sent ? kDarkestSentDb : kDarkestDb;
    const SpectrumLevels& levels = spectrum.average();
    std::array<ImVec2, kSpectrumBins> points;
    const float height = plot.middle - plot.corner.y - 3.0F;
    for (std::size_t k = 0; k < kSpectrumBins; ++k)
        points.at(k) = {plot.x(static_cast<double>(k) * kSpectrumBinHz),
                        plot.middle - 1.5F -
                            std::clamp((levels.at(k) - lowest) / kTraceDb, 0.0F, 1.0F) * height};
    list.AddPolyline(points.data(), static_cast<int>(points.size()), sent ? kSentTrace : kTrace, 0,
                     em(0.12F));
}

void drawScale(ImDrawList& list, const Plot& plot, Band band) {
    constexpr int kTickHz = 500;
    for (int hz = 0; hz <= static_cast<int>(kSpectrumTopHz); hz += kTickHz) {
        const float x = plot.x(hz);
        plot.upright(list, hz, colour::kPictureGrid);
        const std::string text = std::to_string(hz) + " Hz";
        const float wide = ImGui::CalcTextSize(text.c_str()).x;
        const float left = std::clamp(x - wide / 2.0F, plot.corner.x,
                                      std::max(plot.corner.x, plot.corner.x + plot.width - wide));
        list.AddText({left, plot.bottom + 2.0F}, ImGui::GetColorU32(colour::kQuiet), text.c_str());
    }
    const AudioSpan span = carriedSpan(band);
    for (const double hz : {span.low_hz, span.high_hz})
        plot.upright(list, hz, kEdge);
}

}  // namespace

// Paints the rows the audio has reached since the last frame, or all of them when the panel's size
// changed.
void WaterfallPanel::paint(const Spectrum& spectrum, const Raster& raster, SDL_Renderer* renderer) {
    // Two lines are needed to go between, so the picture runs one line behind the audio.
    const double reached = static_cast<double>(spectrum.count()) - 2.0 + spectrum.nextLine();
    const auto due = reached < 0.0 ? std::uint64_t{0}
                                   : static_cast<std::uint64_t>(reached / raster.lines_per_row) + 1;
    const auto rows = static_cast<std::uint64_t>(raster.rows);
    std::uint64_t from = std::max(painted_, due - std::min(due, rows));
    if (!texture_ || raster != raster_) {
        texture_ = makeTexture(renderer, raster.width, 2 * raster.rows);
        if (!texture_) return;
        raster_ = raster;
        const std::vector<Rgba> dark(static_cast<std::size_t>(raster.width) * 2 * rows,
                                     levelColour(kDarkestDb));
        paintRows(*texture_, 0, raster.width, dark);
        from = due - std::min(due, rows);
    }
    row_.resize(static_cast<std::size_t>(raster.width));
    for (std::uint64_t r = from; r < due; ++r) {
        paintRow(spectrum, static_cast<double>(r) * raster.lines_per_row, row_);
        const int at = raster.rows - 1 - static_cast<int>(r % rows);
        for (const int y : {at, at + raster.rows})
            paintRows(*texture_, y, raster.width, row_);
    }
    painted_ = due;
}

float WaterfallPanel::scaleHeight() {
    return em(1.2F);
}

void WaterfallPanel::draw(const Desk& desk, const ImVec2& room, SDL_Renderer* renderer) {
    const float height = room.y - scaleHeight();
    if (height < em(2.0F) || room.x < em(2.0F)) return;

    // On whole pixels of the display, one of the texture's to each.
    const ImVec2 density = ImGui::GetIO().DisplayFramebufferScale;
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const ImVec2 corner{wholePixels(at.x, density.x), wholePixels(at.y, density.y)};
    const float trace = wholePixels(height * 0.3F, density.y);
    const Plot plot{.corner = corner,
                    .width = wholePixels(room.x, density.x),
                    .middle = corner.y + trace,
                    .bottom = corner.y + wholePixels(height, density.y)};
    paint(desk.spectrum(),
          {.width = static_cast<int>(std::lround(plot.width * density.x)),
           .rows = static_cast<int>(std::lround((plot.bottom - plot.middle) * density.y)),
           .lines_per_row =
               kSpectrumLinesPerSecond / static_cast<double>(em(kEmPerSecond) * density.y)},
          renderer);

    ImGui::Dummy(room);
    ImDrawList& list = *ImGui::GetWindowDrawList();
    list.AddRectFilled(plot.corner, {plot.corner.x + plot.width, plot.bottom},
                       colour::kPictureBack);
    if (texture_) {
        const auto rows = static_cast<std::uint64_t>(raster_.rows);
        const auto newest = static_cast<float>((rows - painted_ % rows) % rows);
        const float whole_ring = 2.0F * static_cast<float>(rows);
        list.AddImage(reinterpret_cast<ImTextureID>(texture_.get()), {plot.corner.x, plot.middle},
                      {plot.corner.x + plot.width, plot.bottom}, {0.0F, newest / whole_ring},
                      {1.0F, (newest + static_cast<float>(rows)) / whole_ring});
    }
    drawScale(list, plot, desk.station().settings().band);
    if (desk.spectrum().count() != 0 && desk.spectrum().newest() != Sound::NotHeard)
        drawTrace(list, plot, desk.spectrum());
}

}  // namespace ultra::app::gui

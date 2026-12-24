#include "app/gui/heard_panel.hpp"

#include <algorithm>
#include <imgui.h>
#include <optional>
#include <string>

#include "app/gui/style.hpp"
#include "app/words.hpp"

namespace ultra::app::gui {

namespace {

// The constellation is as high as the waterfall and takes at most this part of the width; where
// less than this height is left for it, a dense one's points run together and the waterfall has the
// whole width.
constexpr float kMostOfWidth = 0.4F;
constexpr float kLeastSide = 8.0F;  // in text heights

void drawLevel(const InputLevel& level) {
    constexpr double kLowestDb = -60.0;
    const std::optional<double> peak = level.peakDb();
    const double part = std::clamp(1.0 - peak.value_or(kLowestDb) / kLowestDb, 0.0, 1.0);
    const ImVec4& colour = level.clipping() ? colour::kBad : colour::kGood;
    ImGui::PushStyleColor(ImGuiCol_PlotHistogram, colour);
    const float line = ImGui::GetCursorPosY();
    const float height = em(0.75F);
    ImGui::SetCursorPosY(line + (ImGui::GetFrameHeight() - height) / 2.0F);
    ImGui::ProgressBar(static_cast<float>(part), {em(9.0F), height}, "");
    ImGui::PopStyleColor();
    ImGui::SameLine();
    ImGui::SetCursorPosY(line);
    ImGui::AlignTextToFramePadding();
    if (level.clipping())
        ImGui::TextColored(colour::kBad, "Too loud: turn down the radio's audio output");
    else if (level.silent())
        ImGui::TextColored(colour::kWaiting, "No sound at all: check the cable and the sound card");
    else if (peak)
        ImGui::TextUnformatted(("Peak " + numberText(*peak, 0) + " dB of full scale").c_str());
    else
        ImGui::NewLine();
}

// What the constellation shows, over it and up to `right`. The level's words come first: it is
// left out where it has no room after them.
void caption(const ReceivedConstellation& received, float from, float right) {
    const engine::MemberPoints* const member = received.latest();
    if (member == nullptr) return;
    const std::string text = memberText(*member);
    const float at = right - ImGui::GetStyle().ItemSpacing.x - ImGui::CalcTextSize(text.c_str()).x;
    if (at < from) return;
    ImGui::SameLine(at);
    ImGui::TextColored(member->decoded ? colour::kGood : colour::kWaiting, "%s", text.c_str());
}

}  // namespace

void HeardPanel::title(const Desk& desk) {
    const float right = rightEdge();
    ImGui::AlignTextToFramePadding();
    heading("Received audio");
    ImGui::SameLine(em(10.0F));
    ImGui::AlignTextToFramePadding();
    if (desk.station().snapshot().power == Power::Off)
        quietText("The station is off.");
    else if (desk.spectrum().deaf())
        quietText("Transmitting: the radio hears nothing.");
    else
        drawLevel(desk.level());
    ImGui::SameLine();
    const float level_ends = ImGui::GetCursorPosX();
    const float button = right - em(4.0F);
    if (shown_) caption(desk.station().constellation(), level_ends, button);
    ImGui::SameLine(button);
    if (ImGui::Button(shown_ ? "Hide" : "Show", {em(4.0F), 0.0F})) shown_ = !shown_;
}

void HeardPanel::draw(const Desk& desk, SDL_Renderer* renderer) {
    title(desk);
    if (!shown_) return;
    ImVec2 room = ImGui::GetContentRegionAvail();
    const float side =
        wholePixels(std::min(room.y - WaterfallPanel::scaleHeight(), room.x * kMostOfWidth),
                    ImGui::GetIO().DisplayFramebufferScale.x);
    const bool both = side >= em(kLeastSide);
    if (both) room.x -= side + ImGui::GetStyle().ItemSpacing.x;
    waterfall_.draw(desk, room, renderer);
    if (!both) return;
    ImGui::SameLine();
    constellation_.draw(desk.station().constellation(), side, renderer);
}

}  // namespace ultra::app::gui

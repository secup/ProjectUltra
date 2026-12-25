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

// A bar for the peak; the words go after it.
void drawBar(const std::optional<double>& peak, const ImVec4& colour) {
    constexpr double kLowestDb = -60.0;
    const double part = std::clamp(1.0 - peak.value_or(kLowestDb) / kLowestDb, 0.0, 1.0);
    ImGui::PushStyleColor(ImGuiCol_PlotHistogram, colour);
    const float line = ImGui::GetCursorPosY();
    const float height = em(0.75F);
    ImGui::SetCursorPosY(line + (ImGui::GetFrameHeight() - height) / 2.0F);
    ImGui::ProgressBar(static_cast<float>(part), {em(9.0F), height}, "");
    ImGui::PopStyleColor();
    ImGui::SameLine();
    ImGui::SetCursorPosY(line);
    ImGui::AlignTextToFramePadding();
}

std::string peakText(double peak_db) {
    return "peak " + numberText(peak_db, 0) + " dB of full scale";
}

void drawLevel(const InputLevel& level) {
    const std::optional<double> peak = level.peakDb();
    drawBar(peak, level.clipping() ? colour::kBad : colour::kGood);
    if (level.clipping())
        ImGui::TextColored(colour::kBad, "Too loud: turn down the radio's audio output");
    else if (level.silent())
        ImGui::TextColored(colour::kWaiting, "No sound at all: check the cable and the sound card");
    else if (peak)
        ImGui::TextUnformatted(("Received, " + peakText(*peak)).c_str());
    else
        ImGui::NewLine();
}

void drawSentLevel(const InputLevel& level) {
    const std::optional<double> peak = level.sentPeakDb();
    drawBar(peak, colour::kSent);
    ImGui::TextUnformatted(("Sending, " + peakText(peak.value_or(0.0))).c_str());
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
    heading("Audio");
    ImGui::SameLine(em(10.0F));
    ImGui::AlignTextToFramePadding();
    if (desk.station().snapshot().power == Power::Off)
        quietText("The station is off.");
    else if (desk.spectrum().newest() == Sound::Sent)
        drawSentLevel(desk.level());
    else if (desk.spectrum().newest() == Sound::NotHeard)
        quietText("The radio does not hear now.");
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
    const StationController& station = desk.station();
    const bool hears =
        station.snapshot().power != Power::Off && desk.spectrum().newest() == Sound::Received;
    constellation_.draw(station.constellation(), noMemberText(station.snapshot().call, hears), side,
                        renderer);
}

}  // namespace ultra::app::gui

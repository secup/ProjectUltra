#include "app/gui/alerts_panel.hpp"

#include <imgui.h>
#include <string>

#include "app/gui/style.hpp"
#include "app/radio.hpp"
#include "app/words.hpp"

namespace ultra::app::gui {

namespace {

// The radio's own words where it has some: they may say more than that its PTT does not answer.
const char* headingOf(const StationSnapshot& now) {
    return now.alarm.empty() ? rig::kReleaseUnconfirmed : now.alarm.c_str();
}

std::string whyOf(const StationSnapshot& now) {
    const bool off = now.power == Power::Off;
    const std::string then =
        off ? " Confirm once the radio is in receive." : " Release is being retried.";
    return (now.alarm == rig::kStuckOnAir ? "PTT released, but the radio still reports TX."
                                          : sentence(kNoRelease)) +
           then;
}

// The confirm button stands beside the heading in the least window too.
constexpr float kHeadingScale = 1.75F;
constexpr float kConfirmWidth = 15.0F;
constexpr ImVec4 kUnkeyBack{0.85F, 0.10F, 0.08F, 1.0F};

// An open dialog dims the window behind it, but not this: drawn once more over all, from `from` to
// `to`.
void drawOverDialogs(const char* text, const ImVec2& from, const ImVec2& to) {
    if (!ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopup)) return;
    const ImGuiStyle& style = ImGui::GetStyle();
    ImDrawList* const over = ImGui::GetForegroundDrawList();
    over->AddRectFilled(from, to, ImGui::GetColorU32(kUnkeyBack), style.ChildRounding);
    ImGui::PushFont(nullptr, style.FontSizeBase * kHeadingScale);
    over->AddText({from.x + style.WindowPadding.x, from.y + style.WindowPadding.y},
                  ImGui::GetColorU32(ImGuiCol_Text), text);
    ImGui::PopFont();
}

void drawKeyedRadio(Desk& desk, const StationSnapshot& now) {
    ImGui::PushStyleColor(ImGuiCol_ChildBg, kUnkeyBack);
    if (ImGui::BeginChild("keyed", {0.0F, 0.0F},
                          ImGuiChildFlags_AlwaysUseWindowPadding | ImGuiChildFlags_AutoResizeY)) {
        ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * kHeadingScale);
        ImGui::TextUnformatted(headingOf(now));
        ImGui::PopFont();
        const float heading_width = ImGui::GetItemRectSize().x;
        const bool off = now.power == Power::Off;
        const float button_at = rightEdge() - em(kConfirmWidth);
        if (off) {
            // Beside the heading, or under one that leaves no room.
            if (heading_width + em(1.0F) < button_at) ImGui::SameLine(button_at);
            if (ImGui::Button("Confirm: Not Transmitting", {em(kConfirmWidth), 0.0F}))
                desk.radioIsReleased();
        }
        std::string why = whyOf(now);
        if (off && desk.closing()) why += " The window then closes.";
        ImGui::PushTextWrapPos(0.0F);
        ImGui::TextUnformatted(why.c_str());
        ImGui::PopTextWrapPos();
    }
    ImGui::EndChild();
    ImGui::PopStyleColor();
    drawOverDialogs(headingOf(now), ImGui::GetItemRectMin(), ImGui::GetItemRectMax());
}

// What an operator's stop leaves for them to decide, side by side.
void drawAfterStop(Desk& desk, const StationSnapshot& now) {
    if (now.power != Power::On) return;
    const session::Answering chosen = desk.station().settings().answering;
    const bool silenced =
        desk.station().answering() == session::Answering::Off && chosen != session::Answering::Off;
    const float half = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) / 2.0F;
    if (now.ident_owed) {
        if (stripWith("Send ID", "ident", "Station ID Pending", colour::kRefusalBack,
                      silenced ? half : 0.0F))
            desk.sendOwedIdent();
        if (silenced) ImGui::SameLine();
    }
    if (silenced && stripWith("Resume", "unanswered",
                              chosen == session::Answering::Automatic ? "Auto-Answer Paused"
                                                                      : "Incoming Calls Paused",
                              colour::kRefusalBack))
        desk.setAnswering(chosen);
}

}  // namespace

void drawAlerts(Desk& desk) {
    const StationSnapshot& now = desk.station().snapshot();
    if (now.may_transmit) drawKeyedRadio(desk, now);
    drawAfterStop(desk, now);
    const std::string recording = recordingText(now);
    if (now.recording_failed || now.recording_lost_s > 0.0)
        strip("recording", sentence(recording), colour::kRefusalBack, false);
}

}  // namespace ultra::app::gui

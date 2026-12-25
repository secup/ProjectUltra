#include "app/gui/alerts_panel.hpp"

#include <imgui.h>
#include <string>

#include "app/gui/style.hpp"
#include "app/words.hpp"

namespace ultra::app::gui {

namespace {

constexpr const char* kUnkey = "Unkey the radio by hand";
constexpr ImVec4 kUnkeyBack{0.85F, 0.10F, 0.08F, 1.0F};

// An open dialog dims the window behind it, but not this: drawn once more over all, from `from` to
// `to`.
void drawOverDialogs(const ImVec2& from, const ImVec2& to) {
    if (!ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopup)) return;
    const ImGuiStyle& style = ImGui::GetStyle();
    ImDrawList* const over = ImGui::GetForegroundDrawList();
    over->AddRectFilled(from, to, ImGui::GetColorU32(kUnkeyBack), style.ChildRounding);
    ImGui::PushFont(nullptr, style.FontSizeBase * 1.9F);
    over->AddText({from.x + style.WindowPadding.x, from.y + style.WindowPadding.y},
                  ImGui::GetColorU32(ImGuiCol_Text), kUnkey);
    ImGui::PopFont();
}

void drawKeyedRadio(Desk& desk, const StationSnapshot& now) {
    ImGui::PushStyleColor(ImGuiCol_ChildBg, kUnkeyBack);
    if (ImGui::BeginChild("keyed", {0.0F, 0.0F},
                          ImGuiChildFlags_AlwaysUseWindowPadding | ImGuiChildFlags_AutoResizeY)) {
        ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 1.9F);
        ImGui::TextUnformatted(kUnkey);
        ImGui::PopFont();
        const bool off = now.power == Power::Off;
        ImGui::PushTextWrapPos(0.0F);
        ImGui::TextUnformatted(
            off ? "It may still be transmitting: it never answered the command that releases it. "
                  "See "
                  "that it is not, then confirm it here."
                : "It may be transmitting: it does not answer the command that releases it. The "
                  "station goes on trying.");
        if (off && desk.closing()) ImGui::TextUnformatted("The window stays open until then.");
        ImGui::PopTextWrapPos();
        if (off && ImGui::Button("The radio is not transmitting")) desk.radioIsReleased();
    }
    ImGui::EndChild();
    ImGui::PopStyleColor();
    drawOverDialogs(ImGui::GetItemRectMin(), ImGui::GetItemRectMax());
}

// What an operator's stop leaves for them to decide, side by side.
void drawAfterStop(Desk& desk, const StationSnapshot& now) {
    if (now.power != Power::On) return;
    const session::Answering chosen = desk.station().settings().answering;
    const bool silenced =
        desk.station().answering() == session::Answering::Off && chosen != session::Answering::Off;
    const float half = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) / 2.0F;
    if (now.ident_owed) {
        if (stripWith("Send the ID", "ident", "Station ID not sent yet.", colour::kRefusalBack,
                      silenced ? half : 0.0F))
            desk.sendOwedIdent();
        if (silenced) ImGui::SameLine();
    }
    if (silenced &&
        stripWith("Answer again", "unanswered", "Calls are not answered.", colour::kRefusalBack))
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

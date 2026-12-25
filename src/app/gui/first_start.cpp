#include "app/gui/first_start.hpp"

#include <imgui.h>

#include "app/gui/style.hpp"

namespace ultra::app::gui {

std::optional<SettingsPage> drawFirstStart(Desk& desk) {
    std::optional<SettingsPage> page;
    const ImVec2 room = ImGui::GetContentRegionAvail();
    const float half = (room.x - ImGui::GetStyle().ItemSpacing.x) / 2.0F;
    const float buttons_at = ImGui::GetStyle().WindowPadding.y + em(9.0F);
    if (beginPanel("first station", room.y, half)) {
        heading("Call and answer");
        wrappedText(
            "A station of your own: messages and files to and from others. It transmits, so you "
            "need a licence, your callsign, and a radio connected by its sound and its keying.");
        ImGui::SetCursorPosY(buttons_at);
        if (ImGui::Button("Enter your callsign", {-1.0F, 0.0F})) page = SettingsPage::Station;
    }
    ImGui::EndChild();
    ImGui::SameLine();
    if (beginPanel("first monitor", room.y, half)) {
        heading("Only listen");
        wrappedText(
            "Reads the calls between other stations: who calls whom, their messages, their files. "
            "It never transmits and needs no callsign, only a receiver's sound.");
        ImGui::SetCursorPosY(buttons_at);
        if (ImGui::Button("Listen now", {-1.0F, 0.0F})) desk.toMonitor();
        if (ImGui::Button("Choose the sound input", {-1.0F, 0.0F})) page = SettingsPage::Sound;
    }
    ImGui::EndChild();
    return page;
}

}  // namespace ultra::app::gui

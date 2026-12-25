#include "app/gui/first_start.hpp"

#include <imgui.h>

#include "app/gui/style.hpp"

namespace ultra::app::gui {

std::optional<SettingsPage> drawFirstStart(Desk& desk) {
    std::optional<SettingsPage> page;
    const ImVec2 room = ImGui::GetContentRegionAvail();
    const float half = (room.x - ImGui::GetStyle().ItemSpacing.x) / 2.0F;
    const float buttons_at = ImGui::GetStyle().WindowPadding.y + em(4.5F);
    if (beginPanel("first station", room.y, half)) {
        heading("Station");
        wrappedText("Send and receive messages and files.");
        ImGui::SetCursorPosY(buttons_at);
        if (ImGui::Button("Set Up Station", {-1.0F, 0.0F})) page = SettingsPage::Station;
    }
    ImGui::EndChild();
    ImGui::SameLine();
    if (beginPanel("first monitor", room.y, half)) {
        heading("Monitor");
        wrappedText("Receive only.");
        ImGui::SetCursorPosY(buttons_at);
        if (ImGui::Button("Start Monitor", {-1.0F, 0.0F})) desk.toMonitor();
    }
    ImGui::EndChild();
    return page;
}

}  // namespace ultra::app::gui

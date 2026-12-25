#include "app/gui/monitor_header.hpp"

#include <imgui.h>
#include <string>

#include "app/gui/style.hpp"
#include "app/monitor_words.hpp"
#include "app/words.hpp"

namespace ultra::app::gui {

namespace {

// True when it was pressed and is not the one shown.
bool drawMode(const char* name, bool shown, const char* tip) {
    ImGui::PushStyleColor(ImGuiCol_Button,
                          ImGui::GetColorU32(shown ? ImGuiCol_ButtonActive : ImGuiCol_FrameBg));
    const bool pressed = ImGui::Button(name, {em(kModeWidth), 0.0F});
    ImGui::PopStyleColor();
    ImGui::SetItemTooltip("%s", tip);
    return pressed && !shown;
}

}  // namespace

void drawModeSwitch(Desk& desk) {
    const bool monitors = desk.inMonitor();
    ImGui::BeginGroup();
    if (drawMode("Station", !monitors, "Send and receive messages and files.")) desk.toStation();
    if (drawMode("Monitor", monitors, "Receive only: the station is off while monitoring."))
        desk.toMonitor();
    ImGui::EndGroup();
}

Title monitorTitle(const Monitoring& monitoring) {
    if (!monitoring.on()) return {.text = "Monitor", .detail = "Stopped"};
    const std::string air = airText(monitoring.air());
    return {.text = "Monitor", .detail = air.empty() ? kCheckingChannel : air};
}

bool drawMonitorControls(Desk& desk) {
    const Monitoring& monitoring = desk.monitoring();
    const OperatorSettings& settings = desk.station().settings();
    ImGui::BeginGroup();
    const auto cut = [](const std::string& text) {
        ImGui::AlignTextToFramePadding();
        const ImVec2 at = ImGui::GetCursorScreenPos();
        ImGui::PushClipRect({at.x, at.y - em(1.0F)}, {at.x + em(16.5F), at.y + em(2.0F)}, true);
        ImGui::TextUnformatted(text.c_str());
        ImGui::PopClipRect();
        ImGui::SetItemTooltip("%s", text.c_str());
        ImGui::SameLine(em(17.0F));
    };
    cut(monitoring.on() ? "Input: " + monitoring.capture() : "Input Closed");
    const bool wants_settings = ImGui::Button("Settings", {em(8.0F), 0.0F});
    cut(settings.monitor_save ? "Auto-Save On" : "");
    if (monitoring.on())
        ImGui::NewLine();
    else if (ImGui::Button("Start", {em(8.0F), 0.0F}))
        desk.toMonitor();
    ImGui::EndGroup();
    return wants_settings;
}

void drawMonitorWarnings(const Monitoring& monitoring) {
    if (!monitoring.fault().empty())
        strip("monitor fault", "Monitor stopped. " + sentence(monitoring.fault()),
              colour::kFaultBack, false);
    if (!monitoring.filesProblem().empty())
        strip("names", sentence(monitoring.filesProblem()), colour::kRefusalBack, false);
    if (monitoring.lostSeconds() > 0.0)
        strip("lost",
              "Computer too slow: " + numberText(monitoring.lostSeconds(), 1) +
                  " s of audio skipped.",
              colour::kRefusalBack, false);
}

}  // namespace ultra::app::gui

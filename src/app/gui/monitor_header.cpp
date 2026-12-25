#include "app/gui/monitor_header.hpp"

#include <imgui.h>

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
    if (drawMode("Station", !monitors, "Calls and answers other stations.")) desk.toStation();
    if (drawMode("Monitor", monitors,
                 "Only listens, and reads the calls between other stations.\n"
                 "The station is off meanwhile and comes back as it was."))
        desk.toMonitor();
    ImGui::EndGroup();
}

std::string monitorHeadline(const Monitoring& monitoring) {
    return monitoring.on() ? "Monitoring: never transmits" : "Not listening";
}

std::string monitorDetail(const Monitoring& monitoring) {
    if (!monitoring.on()) return "What was heard is still here";
    const std::string air = airText(monitoring.air());
    return "On the frequency: " + (air.empty() ? "it listens a moment longer" : air);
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
    cut(monitoring.on() ? "Hears: " + monitoring.capture() : "The sound input is closed");
    const bool wants_settings = ImGui::Button("Settings", {em(8.0F), 0.0F});
    cut(settings.monitor_save
            ? "Saves files, " + numberText(settings.monitor_mb_a_day, 0) + " MB a day"
            : "Files are saved by hand");
    if (monitoring.on())
        ImGui::NewLine();
    else if (ImGui::Button("Listen again", {em(8.0F), 0.0F}))
        desk.toMonitor();
    ImGui::EndGroup();
    return wants_settings;
}

void drawMonitorWarnings(const Monitoring& monitoring) {
    if (!monitoring.fault().empty())
        strip("monitor fault", sentence("the listening stopped: " + monitoring.fault()),
              colour::kFaultBack, false);
    if (!monitoring.filesProblem().empty())
        strip("names", sentence(monitoring.filesProblem()), colour::kRefusalBack, false);
    if (monitoring.lostSeconds() > 0.0)
        strip("lost",
              "This computer was too slow to read all: " + numberText(monitoring.lostSeconds(), 1) +
                  " s were left out.",
              colour::kRefusalBack, false);
}

}  // namespace ultra::app::gui

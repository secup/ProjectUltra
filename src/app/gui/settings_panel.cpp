#include "app/gui/settings_panel.hpp"

#include <algorithm>
#include <imgui.h>
#include <imgui_stdlib.h>
#include <vector>

#include "app/gui/form.hpp"
#include "app/gui/keying_fields.hpp"
#include "app/gui/style.hpp"
#include "app/words.hpp"

namespace ultra::app::gui {

namespace {

constexpr const char* kTitle = "Settings";

}  // namespace

void SettingsPanel::open(const OperatorSettings& settings) {
    draft_ = settings;
    error_.clear();
    listDevices();
    opening_ = true;
}

void SettingsPanel::listDevices() {
    std::string error;
    const std::optional<Devices> found = list_(error);
    devices_ = found.value_or(Devices{});
    if (!found) error_ = error;
}

void SettingsPanel::fields(const StationSnapshot& now) {
    formLabel("Your callsign");
    ImGui::SetNextItemWidth(em(12.0F));
    ImGui::InputText("##callsign", &draft_.callsign,
                     ImGuiInputTextFlags_CharsUppercase | ImGuiInputTextFlags_CharsNoBlank);
    constexpr const char* kSystems = "The system's default";
    formChoice("Sound from the radio", draft_.capture, devices_.cards.capture, kSystems);
    formChoice("Sound to the radio", draft_.playback, devices_.cards.playback, kSystems);
    double level_pct = draft_.tx_level * 100.0;
    formNumber("Transmit level", level_pct, "%.1f %%");
    draft_.tx_level = level_pct / 100.0;
    drawKeyingFields(draft_, devices_.ports, now.slowest_command_ms);
    constexpr const char* kBuffering = "The sound card's own buffering";
    formOptional("Input latency", draft_.input_latency_ms, "%.0f ms", 30.0, kBuffering);
    formOptional("Output latency", draft_.output_latency_ms, "%.0f ms", 30.0, kBuffering);
    formSwitch("Keep a call open", draft_.keep_open, "Both send in turn until one hangs up");
    formSwitch("Record", draft_.recording, "All heard and played, 700 MB an hour");
    if (draft_.recording)
        formText("Recording's folder", draft_.recording_folder, "A folder's path");
    formNumber("Duty measured over", draft_.duty_window_min, "%.0f min");
    formOptional("Radio's duty limit", draft_.duty_limit_pct, "%.0f %%", 50.0, "None");
    formOptional("Longest transmission", draft_.duty_longest_s, "%.0f s", 120.0, "No limit");
}

void SettingsPanel::draw(Desk& desk) {
    if (std::exchange(opening_, false)) ImGui::OpenPopup(kTitle);
    const ImGuiViewport* const view = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(view->GetCenter(), ImGuiCond_Always, {0.5F, 0.5F});
    ImGui::SetNextWindowSize({std::min(em(38.0F), view->Size.x * 0.95F), 0.0F});
    ImGui::SetNextWindowSizeConstraints({0.0F, 0.0F}, {view->Size.x, view->Size.y * 0.95F});
    if (!ImGui::BeginPopupModal(kTitle, nullptr, ImGuiWindowFlags_NoMove)) return;
    if (ImGui::BeginTable("fields", 2)) {
        ImGui::TableSetupColumn("name", ImGuiTableColumnFlags_WidthFixed, em(12.0F));
        ImGui::TableSetupColumn("value", ImGuiTableColumnFlags_WidthStretch);
        fields(desk.station().snapshot());
        ImGui::EndTable();
    }
    if (!error_.empty()) strip("refused", sentence(error_), colour::kFaultBack, false);
    if (ImGui::Button("Save", {em(7.0F), 0.0F}) && desk.apply(draft_, error_))
        ImGui::CloseCurrentPopup();
    ImGui::SameLine();
    if (ImGui::Button("Cancel", {em(7.0F), 0.0F}) || ImGui::IsKeyPressed(ImGuiKey_Escape, false))
        ImGui::CloseCurrentPopup();
    ImGui::SameLine();
    if (ImGui::Button("List devices again")) listDevices();
    ImGui::EndPopup();
}

}  // namespace ultra::app::gui

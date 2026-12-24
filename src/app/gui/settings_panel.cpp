#include "app/gui/settings_panel.hpp"

#include <algorithm>
#include <imgui.h>
#include <imgui_stdlib.h>
#include <vector>

#include "app/gui/style.hpp"
#include "app/words.hpp"

namespace ultra::app::gui {

namespace {

constexpr const char* kTitle = "Settings";

void label(const char* text) {
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(text);
    ImGui::TableNextColumn();
}

void device(const char* text, std::string& chosen, const std::vector<std::string>& offered) {
    label(text);
    ImGui::PushID(text);
    ImGui::SetNextItemWidth(-1.0F);
    if (ImGui::BeginCombo("##device", chosen.empty() ? "The system's default" : chosen.c_str())) {
        if (ImGui::Selectable("The system's default", chosen.empty())) chosen.clear();
        for (const std::string& name : offered)
            if (ImGui::Selectable(name.c_str(), chosen == name)) chosen = name;
        ImGui::EndCombo();
    }
    ImGui::PopID();
}

void number(const char* text, double& value, const char* format) {
    label(text);
    ImGui::PushID(text);
    ImGui::SetNextItemWidth(em(8.0F));
    ImGui::InputDouble("##value", &value, 0.0, 0.0, format);
    ImGui::PopID();
}

// A value that may be left out, `unset` saying what holds then; `first` is where it starts.
void optionalNumber(const char* text, std::optional<double>& value, const char* format,
                    double first, const char* unset) {
    label(text);
    ImGui::PushID(text);
    bool set = value.has_value();
    if (ImGui::Checkbox("##set", &set)) value = set ? std::optional(first) : std::nullopt;
    ImGui::SameLine();
    if (value) {
        ImGui::SetNextItemWidth(em(8.0F));
        ImGui::InputDouble("##value", &*value, 0.0, 0.0, format);
    } else {
        ImGui::AlignTextToFramePadding();
        quietText(unset);
    }
    ImGui::PopID();
}

}  // namespace

void SettingsPanel::open(const OperatorSettings& settings) {
    draft_ = settings;
    error_.clear();
    listDevices();
    opening_ = true;
}

void SettingsPanel::listDevices() {
    std::string error;
    const std::optional<audio::CardDevices> found = list_(error);
    devices_ = found.value_or(audio::CardDevices{});
    if (!found) error_ = error;
}

void SettingsPanel::fields() {
    label("Your callsign");
    ImGui::SetNextItemWidth(em(12.0F));
    ImGui::InputText("##callsign", &draft_.callsign,
                     ImGuiInputTextFlags_CharsUppercase | ImGuiInputTextFlags_CharsNoBlank);
    device("Sound from the radio", draft_.capture, devices_.capture);
    device("Sound to the radio", draft_.playback, devices_.playback);
    double level_pct = draft_.tx_level * 100.0;
    number("Transmit level", level_pct, "%.1f %%");
    draft_.tx_level = level_pct / 100.0;
    number("VOX attack", draft_.vox_attack_ms, "%.0f ms");
    number("VOX hang", draft_.vox_hang_ms, "%.0f ms");
    number("Receiver's recovery", draft_.rx_recovery_ms, "%.0f ms");
    constexpr const char* kBuffering = "The sound card's own buffering";
    optionalNumber("Input latency", draft_.input_latency_ms, "%.0f ms", 30.0, kBuffering);
    optionalNumber("Output latency", draft_.output_latency_ms, "%.0f ms", 30.0, kBuffering);
    number("Duty measured over", draft_.duty_window_min, "%.0f min");
    optionalNumber("Radio's duty limit", draft_.duty_limit_pct, "%.0f %%", 50.0, "None");
    optionalNumber("Longest transmission", draft_.duty_longest_s, "%.0f s", 120.0, "No limit");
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
        fields();
        ImGui::EndTable();
    }
    if (!error_.empty()) strip("refused", sentence(error_), colour::kFaultBack, false);
    if (ImGui::Button("Save", {em(7.0F), 0.0F}) && desk.apply(draft_, error_))
        ImGui::CloseCurrentPopup();
    ImGui::SameLine();
    if (ImGui::Button("Cancel", {em(7.0F), 0.0F}) || ImGui::IsKeyPressed(ImGuiKey_Escape, false))
        ImGui::CloseCurrentPopup();
    ImGui::SameLine();
    if (ImGui::Button("List sound cards again")) listDevices();
    ImGui::EndPopup();
}

}  // namespace ultra::app::gui

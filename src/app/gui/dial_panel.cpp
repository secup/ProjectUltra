#include "app/gui/dial_panel.hpp"

#include <array>
#include <cstdint>
#include <imgui.h>
#include <imgui_stdlib.h>
#include <optional>
#include <utility>

#include "app/frequency.hpp"
#include "app/gui/style.hpp"
#include "app/words.hpp"

namespace ultra::app::gui {

namespace {

constexpr const char* kPopup = "tune";
constexpr std::array kModes{std::pair{"", "Leave the mode"}, std::pair{"PKTUSB", "USB data"},
                            std::pair{"USB", "USB"}};

bool canTune(const StationSnapshot& now) {
    return now.power == Power::On && now.call.phase == CallPhase::Idle && !now.transmitting;
}

std::string aboutIt(const Desk& desk, const rig::RadioState& radio) {
    const StationSnapshot& now = desk.station().snapshot();
    std::string text;
    if (desk.inMonitor())
        text = "The monitor only reads the radio: it never keys or sets it.\n";
    else if (now.power == Power::Off)
        text = "As the radio was when the station was turned off.\n";
    else if (!radio.live && radio.age_s)
        text = "Read " + numberText(*radio.age_s, 0) + " s ago: not while a call is up.\n";
    if (!isUpperSideband(radio.mode))
        text +=
            "Other stations expect the upper sideband: set the radio to USB,\n"
            "or to its data mode on USB.\n";
    if (desk.inMonitor()) return text;
    return text + (canTune(now) ? "Click to change it." : "Change it while no call is up.");
}

}  // namespace

bool DialPanel::shown(const Desk& desk) {
    const std::optional<rig::RadioState>& radio = desk.radio();
    return radio && radio->frequency_hz;
}

void DialPanel::draw(Desk& desk) {
    const StationSnapshot& now = desk.station().snapshot();
    const std::optional<rig::RadioState>& known = desk.radio();
    if (!known || !known->frequency_hz) return;
    const rig::RadioState& radio = *known;
    const std::string digits = frequencyText(*radio.frequency_hz);
    const ImVec4 usual = ImGui::GetStyleColorVec4(ImGuiCol_Text);
    const ImVec4 lit = radio.live ? usual : colour::kQuiet;
    ImGui::BeginGroup();
    ImGui::PushStyleColor(ImGuiCol_Text, lit);
    ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 1.9F);
    const float line = ImGui::GetTextLineHeight();
    ImGui::TextUnformatted(digits.c_str());
    ImGui::PopFont();
    ImGui::SameLine(0.0F, em(0.3F));
    // On the digits' line of writing.
    ImGui::SetCursorPosY(ImGui::GetCursorPosY() + (line - ImGui::GetTextLineHeight()) * 0.8F);
    ImGui::TextUnformatted("MHz");
    ImGui::PopStyleColor();
    const bool wrong = !isUpperSideband(radio.mode);
    ImGui::PushStyleColor(ImGuiCol_Text, wrong ? colour::kWaiting : lit);
    ImGui::TextUnformatted(radio.mode.empty() ? "Mode not known" : modeText(radio.mode).c_str());
    ImGui::PopStyleColor();
    ImGui::EndGroup();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", aboutIt(desk, radio).c_str());
    if (ImGui::IsItemClicked() && canTune(now)) {
        typed_ = digits;
        mode_.clear();
        ImGui::OpenPopup(kPopup);
    }
    change(desk);
}

void DialPanel::change(Desk& desk) {
    if (!ImGui::BeginPopup(kPopup)) return;
    fieldLabel("Frequency, in MHz");
    ImGui::SetNextItemWidth(em(14.0F));
    if (ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
    const bool entered =
        ImGui::InputText("##frequency", &typed_,
                         ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_AutoSelectAll);
    const std::optional<std::int64_t> hz = frequencyOf(typed_);
    quietText(hz ? frequencyText(*hz) + " MHz" : "Such as 7.102 or 7.102.000");
    for (const auto& [mode, text] : kModes)
        if (ImGui::RadioButton(text, mode_ == mode)) mode_ = mode;
    const bool can = hz && canTune(desk.station().snapshot());
    ImGui::BeginDisabled(!can);
    const bool set = ImGui::Button("Set", {em(6.5F), 0.0F}) || entered;
    if (hz && can && set) {
        desk.tune(*hz, mode_);
        ImGui::CloseCurrentPopup();
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button("Cancel", {em(6.5F), 0.0F}) || ImGui::Shortcut(ImGuiKey_Escape))
        ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
}

}  // namespace ultra::app::gui

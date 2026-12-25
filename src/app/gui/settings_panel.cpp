#include "app/gui/settings_panel.hpp"

#include <algorithm>
#include <imgui.h>
#include <imgui_stdlib.h>

#include "app/gui/choices.hpp"
#include "app/gui/form.hpp"
#include "app/gui/keying_fields.hpp"
#include "app/gui/style.hpp"
#include "app/words.hpp"

namespace ultra::app::gui {

namespace {

constexpr const char* kTitle = "Settings";
constexpr std::array<const char*, kSettingsPages.size()> kPageNames{
    "Station", "Sound", "Radio", "Limits and recording", "Monitor"};
// Every page's, so that the window keeps its size from one to the next.
constexpr float kPageHeight = 25.0F;

// One tab, marked while something is wrong on its page; true while it is the page shown.
bool drawTab(SettingsPage page, bool wrong, bool turn_to) {
    const char* const name = kPageNames.at(indexOf(page));
    const std::string label = std::string(name) + (wrong ? " (!)" : "") + "###" + name;
    if (wrong) ImGui::PushStyleColor(ImGuiCol_Text, colour::kWaiting);
    const bool shown = ImGui::BeginTabItem(
        label.c_str(), nullptr, turn_to ? ImGuiTabItemFlags_SetSelected : ImGuiTabItemFlags_None);
    if (wrong) ImGui::PopStyleColor();
    if (shown) ImGui::EndTabItem();
    return shown;
}

}  // namespace

void SettingsPanel::open(const OperatorSettings& settings, SettingsPage page) {
    draft_ = settings;
    error_.clear();
    listDevices();
    opening_ = true;
    turn_to_ = page;
    sound_times_ = settings.input_latency_ms || settings.output_latency_ms;
    radio_times_ = !usualKeyingTimes(settings);
}

void SettingsPanel::listDevices() {
    std::string error;
    const std::optional<Devices> found = list_(error);
    devices_ = found.value_or(Devices{});
    if (!found) error_ = error;
}

void SettingsPanel::station() {
    if (beginForm("station")) {
        formLabel("Your callsign");
        ImGui::SetNextItemWidth(em(12.0F));
        ImGui::InputTextWithHint(
            "##callsign", "None: only listens", &draft_.callsign,
            ImGuiInputTextFlags_CharsUppercase | ImGuiInputTextFlags_CharsNoBlank);
        formLabel("When a station calls");
        chooseAnswering(draft_.answering, em(16.0F));
        formSwitch("Keep a call open", draft_.keep_open, "Both send in turn until one hangs up");
        formSwitch("Listen first", draft_.listen_first, "Calls once nobody is heard");
        formLabel("Bandwidth");
        chooseBand(draft_.band, em(7.0F));
        endForm();
    }
}

void SettingsPanel::sound() {
    if (beginForm("sound")) {
        constexpr const char* kSystems = "The system's default";
        formChoice("Sound from the radio", draft_.capture, devices_.cards.capture, kSystems);
        formChoice("Sound to the radio", draft_.playback, devices_.cards.playback, kSystems);
        double level_pct = draft_.tx_level * 100.0;
        formNumber("Transmit level", level_pct, "%.1f %%");
        draft_.tx_level = level_pct / 100.0;
        endForm();
    }
    if (beginTiming("sound times", sound_times_)) {
        constexpr const char* kBuffering = "Usually the card's own";
        formTime("Input latency", draft_.input_latency_ms, 30.0, kBuffering);
        formTime("Output latency", draft_.output_latency_ms, 30.0, kBuffering);
        endForm();
    }
}

void SettingsPanel::limits() {
    if (beginForm("limits")) {
        formNumber("Duty measured over", draft_.duty_window_min, "%.0f min");
        formOptional("Radio's duty limit", draft_.duty_limit_pct, "%.0f %%", 50.0, "None");
        formOptional("Longest transmission", draft_.duty_longest_s, "%.0f s", 120.0, "No limit");
        formSwitch("Record", draft_.recording, "All heard and played, 700 MB an hour");
        if (draft_.recording)
            formText("Recording's folder", draft_.recording_folder, "A folder's path");
        endForm();
    }
}

void SettingsPanel::monitor() {
    if (beginForm("monitor")) {
        formSwitch("Save files heard", draft_.monitor_save, "What others send each other");
        if (draft_.monitor_save) {
            formText("Their folder", draft_.monitor_folder, "A folder's path");
            formNumber("At most a day", draft_.monitor_mb_a_day, "%.0f MB");
        }
        endForm();
    }
    quietText(
        "Files are saved as they are heard, with nobody watching, and never opened. Messages stay "
        "in the monitor's list, where any file can also be saved by hand.");
}

void SettingsPanel::fields(const StationSnapshot& now) {
    switch (page_) {
        case SettingsPage::Station:
            return station();
        case SettingsPage::Sound:
            return sound();
        case SettingsPage::Radio:
            return drawKeyingFields(draft_, devices_.ports, now.slowest_command_ms, radio_times_);
        case SettingsPage::Limits:
            return limits();
        case SettingsPage::Monitor:
            return monitor();
    }
}

void SettingsPanel::pages(const PageFaults& faults, const StationSnapshot& now) {
    const std::optional<SettingsPage> turn_to = std::exchange(turn_to_, std::nullopt);
    if (turn_to) page_ = *turn_to;
    if (ImGui::BeginTabBar("pages")) {
        for (const SettingsPage page : kSettingsPages)
            if (drawTab(page, !faults.at(indexOf(page)).empty(), turn_to == page) && !turn_to)
                page_ = page;
        ImGui::EndTabBar();
    }
    if (ImGui::BeginChild("page", {0.0F, em(kPageHeight)})) {
        fields(now);
        if (const std::string& fault = faults.at(indexOf(page_)); !fault.empty()) {
            ImGui::PushStyleColor(ImGuiCol_Text, colour::kBad);
            ImGui::TextWrapped("%s", sentence(fault).c_str());
            ImGui::PopStyleColor();
        }
    }
    ImGui::EndChild();
}

void SettingsPanel::buttons(const PageFaults& faults, Desk& desk) {
    if (ImGui::Button("Save", {em(7.0F), 0.0F})) {
        const auto wrong = std::ranges::find_if_not(faults, &std::string::empty);
        if (wrong != faults.end())
            turn_to_ = kSettingsPages.at(static_cast<std::size_t>(wrong - faults.begin()));
        else if (desk.apply(draft_, error_))
            ImGui::CloseCurrentPopup();
    }
    ImGui::SameLine();
    if (ImGui::Button("Cancel", {em(7.0F), 0.0F}) || ImGui::IsKeyPressed(ImGuiKey_Escape, false))
        ImGui::CloseCurrentPopup();
    if (page_ != SettingsPage::Sound && page_ != SettingsPage::Radio) return;
    ImGui::SameLine();
    if (ImGui::Button("List devices again")) listDevices();
}

void SettingsPanel::draw(Desk& desk) {
    if (std::exchange(opening_, false)) ImGui::OpenPopup(kTitle);
    const ImGuiViewport* const view = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(view->GetCenter(), ImGuiCond_Always, {0.5F, 0.5F});
    ImGui::SetNextWindowSize({std::min(em(38.0F), view->Size.x * 0.95F), 0.0F});
    ImGui::SetNextWindowSizeConstraints({0.0F, 0.0F}, {view->Size.x, view->Size.y * 0.95F});
    if (!ImGui::BeginPopupModal(kTitle, nullptr, ImGuiWindowFlags_NoMove)) return;
    const PageFaults faults = faultsIn(draft_);
    pages(faults, desk.station().snapshot());
    if (!error_.empty()) strip("refused", sentence(error_), colour::kFaultBack, false);
    buttons(faults, desk);
    ImGui::EndPopup();
}

}  // namespace ultra::app::gui

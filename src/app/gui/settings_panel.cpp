#include "app/gui/settings_panel.hpp"

#include <algorithm>
#include <imgui.h>
#include <imgui_stdlib.h>
#include <optional>
#include <string>

#include "app/gui/choices.hpp"
#include "app/gui/form.hpp"
#include "app/gui/style.hpp"
#include "app/operator_settings.hpp"
#include "app/words.hpp"
#include "base/sample_time.hpp"

namespace ultra::app::gui {

namespace {

constexpr const char* kTitle = "Settings";
constexpr std::array<const char*, kSettingsPages.size()> kPageNames{
    "Station", "Audio", "Radio", "Transmit & Recording", "Monitor", "TNC"};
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
    radio_.open(settings);
}

void SettingsPanel::listDevices() {
    std::string error;
    const std::optional<Devices> found = list_(error);
    devices_ = found.value_or(Devices{});
    if (!found) error_ = error;
}

void SettingsPanel::station() {
    if (beginForm("station")) {
        formLabel("Callsign");
        ImGui::SetNextItemWidth(em(12.0F));
        ImGui::InputTextWithHint(
            "##callsign", "None (monitor only)", &draft_.callsign,
            ImGuiInputTextFlags_CharsUppercase | ImGuiInputTextFlags_CharsNoBlank);
        formLabel("Incoming Calls");
        chooseAnswering(draft_.answering, em(16.0F));
        formSwitch("Keep Connection Open", draft_.keep_open,
                   "The connection stays open until one station disconnects.");
        formSwitch("Check Channel Before Calling", draft_.listen_first,
                   "Calls wait until no signal is heard.");
        formLabel("Bandwidth");
        chooseBand(draft_.band, em(7.0F));
        endForm();
    }
}

void SettingsPanel::audio() {
    if (beginForm("audio")) {
        formChoice("Input", draft_.capture, devices_.cards.capture, "Select...");
        formLabel("Input Channel", "Select Left or Right if the radio is on that channel only.");
        chooseInputChannel(draft_.input_channel, em(14.0F));
        formChoice("Output", draft_.playback, devices_.cards.playback, "Select...");
        double level_pct = draft_.tx_level * 100.0;
        formNumber("TX Level", level_pct, "%.1f %%");
        draft_.tx_level = level_pct / 100.0;
        endForm();
    }
    if (beginAdvanced("sound times", sound_times_)) {
        const CardLatency card = assumedLatency({});
        const auto time = [](const char* text, std::optional<double>& ms, SampleTime assumed) {
            formTime(text, ms, static_cast<double>(assumed) / static_cast<double>(kSamplesPerMs));
        };
        time("Input Latency", draft_.input_latency_ms, card.input);
        time("Output Latency", draft_.output_latency_ms, card.output);
        endForm();
    }
}

void SettingsPanel::limits() {
    if (beginForm("limits")) {
        formOptional("Duty Cycle Limit", draft_.duty_limit_pct, "%.0f %%", 50.0, "None");
        formNumber("Averaging Time", draft_.duty_window_min, "%.0f min");
        formOptional("Max TX Time", draft_.duty_longest_s, "%.0f s", 120.0, "None");
        formSwitch("Record Audio", draft_.recording,
                   "Records received and transmitted audio, about 700 MB per hour.");
        if (draft_.recording) formText("Recording Folder", draft_.recording_folder, "Folder path");
        endForm();
    }
}

void SettingsPanel::monitor() {
    if (beginForm("monitor")) {
        formSwitch("Auto-Save Files", draft_.monitor_save,
                   "Saves received files without asking and never opens them.");
        if (draft_.monitor_save) {
            formText("Folder", draft_.monitor_folder, "Folder path");
            formNumber("Daily Limit", draft_.monitor_mb_a_day, "%.0f MB");
        }
        endForm();
    }
}

void SettingsPanel::tnc() {
    if (beginForm("tnc")) {
        formText("Address", draft_.host_address, "127.0.0.1");
        formWhole("Port", draft_.host_port);
        formSwitch("Send ID After Abort", draft_.ident_after_abort,
                   "Sends the station ID after the host program aborts.");
        formText("Received Folder", draft_.received_folder, "Folder path");
        endForm();
    }
}

void SettingsPanel::fields(Desk& desk) {
    switch (page_) {
        case SettingsPage::Station:
            return station();
        case SettingsPage::Audio:
            return audio();
        case SettingsPage::Radio:
            return radio_.draw(draft_, devices_.ports, desk);
        case SettingsPage::Limits:
            return limits();
        case SettingsPage::Monitor:
            return monitor();
        case SettingsPage::Tnc:
            return tnc();
    }
}

void SettingsPanel::pages(const PageFaults& faults, Desk& desk) {
    const std::optional<SettingsPage> turn_to = std::exchange(turn_to_, std::nullopt);
    if (turn_to) page_ = *turn_to;
    if (ImGui::BeginTabBar("pages")) {
        for (const SettingsPage page : kSettingsPages)
            if (drawTab(page, !faults.at(indexOf(page)).empty(), turn_to == page) && !turn_to)
                page_ = page;
        ImGui::EndTabBar();
    }
    if (ImGui::BeginChild("page", {0.0F, em(kPageHeight)})) {
        fields(desk);
        if (const std::string& fault = faults.at(indexOf(page_)); !fault.empty()) {
            ImGui::PushStyleColor(ImGuiCol_Text, colour::kBad);
            ImGui::TextWrapped("%s", sentence(fault).c_str());
            ImGui::PopStyleColor();
        }
    }
    ImGui::EndChild();
}

void SettingsPanel::buttons(const PageFaults& faults, Desk& desk) {
    ImGui::BeginDisabled(desk.station().snapshot().power == Power::Testing);
    const bool save = ImGui::Button("Save", {em(7.0F), 0.0F});
    ImGui::EndDisabled();
    if (save) {
        const auto wrong = std::ranges::find_if_not(faults, &std::string::empty);
        if (!faults.at(indexOf(page_)).empty())
            turn_to_ = page_;  // said there already
        else if (wrong != faults.end())
            turn_to_ = kSettingsPages.at(static_cast<std::size_t>(wrong - faults.begin()));
        else if (desk.apply(draft_, error_))
            ImGui::CloseCurrentPopup();
    }
    ImGui::SameLine();
    if (ImGui::Button("Cancel", {em(7.0F), 0.0F}) || ImGui::Shortcut(ImGuiKey_Escape))
        ImGui::CloseCurrentPopup();
    if (page_ != SettingsPage::Audio && page_ != SettingsPage::Radio) return;
    ImGui::SameLine();
    if (ImGui::Button("Refresh Devices")) listDevices();
}

void SettingsPanel::draw(Desk& desk) {
    if (std::exchange(opening_, false)) ImGui::OpenPopup(kTitle);
    const ImGuiViewport* const view = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(view->GetCenter(), ImGuiCond_Always, {0.5F, 0.5F});
    ImGui::SetNextWindowSize({std::min(em(38.0F), view->Size.x * 0.95F), 0.0F});
    ImGui::SetNextWindowSizeConstraints({0.0F, 0.0F}, {view->Size.x, view->Size.y * 0.95F});
    if (!ImGui::BeginPopupModal(kTitle, nullptr, ImGuiWindowFlags_NoMove)) return;
    const PageFaults faults = faultsIn(draft_);
    pages(faults, desk);
    if (!error_.empty()) strip("refused", sentence(error_), colour::kFaultBack, false);
    buttons(faults, desk);
    ImGui::EndPopup();
}

}  // namespace ultra::app::gui

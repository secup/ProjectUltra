// The settings window: each page as it opens and with its times shown, what is wrong on one, and
// that none scrolls at any size.

#include <imgui_internal.h>
#include <string>
#include <utility>

#include "app/gui/settings_faults.hpp"
#include "app/gui/style.hpp"
#include "app/words.hpp"
#include "audio/input_channel.hpp"
#include "pictures.hpp"
#include "rig/radio_models.hpp"

namespace ultra::app::gui {

namespace {

void nothingScrolls() {
    for (const ImGuiWindow* const window : ImGui::GetCurrentContext()->Windows)
        if (window->Active && window->RootWindow->Name == std::string("Settings"))
            CHECK(window->ScrollMax.x <= 0.0F && window->ScrollMax.y <= 0.0F);
}

void theSettingsOf(Pictures& pictures, const OperatorSettings& settings, SettingsPage page,
                   const std::string& name) {
    SimulatedComputer computer(1);
    StationController station(settings, computer.machine());
    Desk desk(station, {});
    View view(desk, twoCards);
    view.openSettings(page);
    pictures.take(view, name);
    nothingScrolls();
}

const ImGuiWindow* theWindow() {
    return ImGui::FindWindowByName("Settings");
}

std::string pageShown() {
    ImGuiContext& all = *ImGui::GetCurrentContext();
    for (int n = 0; n < all.TabBars.GetMapSize(); ++n)
        if (ImGuiTabBar* const bar = all.TabBars.TryGetMapData(n))
            for (ImGuiTabItem& tab : bar->Tabs)
                if (tab.ID == bar->SelectedTabId) return ImGui::TabBarGetTabName(bar, &tab);
    return {};
}

void clickSave(Pictures& pictures, View& view) {
    const ImGuiWindow& window = *theWindow();
    ImGuiIO& io = ImGui::GetIO();
    io.AddMousePosEvent(window.Pos.x + em(3.0F), window.Pos.y + window.Size.y - em(1.6F));
    pictures.settle(view);
    for (const bool down : {true, false}) {
        io.AddMouseButtonEvent(ImGuiMouseButton_Left, down);
        pictures.settle(view);
    }
}

// Save turns to the page that is wrong; with none, it closes.
void theSaving(Pictures& pictures) {
    for (const bool wrong : {true, false}) {
        SimulatedComputer computer(1);
        OperatorSettings settings = operatorOf("VE2ABC");
        if (wrong) settings.rx_recovery_ms = 9000.0;
        StationController station(settings, computer.machine());
        Desk desk(station, {});
        View view(desk, twoCards);
        view.openSettings();
        pictures.settle(view);
        CHECK(pageShown().starts_with("Station"));
        clickSave(pictures, view);
        CHECK(theWindow()->Active == wrong);
        if (wrong) CHECK(pageShown().starts_with("Radio (!)"));
    }
}

// Each page finds its own faults, and what no page has alone is the radio's.
void theFaultsPages() {
    const auto only = [](const OperatorSettings& settings, SettingsPage page) {
        const PageFaults faults = faultsIn(settings);
        for (const SettingsPage other : kSettingsPages)
            CHECK(faults.at(indexOf(other)).empty() == (other != page));
    };
    const OperatorSettings good = operatorOf("VE2ABC");
    for (const std::string& fault : faultsIn(good))
        CHECK(fault.empty());
    OperatorSettings wrong = good;
    wrong.callsign = "NO CALL";
    only(wrong, SettingsPage::Station);
    wrong = good;
    wrong.tx_level = 2.0;
    only(wrong, SettingsPage::Audio);
    wrong = good;
    wrong.input_latency_ms = 2000.0;
    only(wrong, SettingsPage::Audio);
    wrong = good;
    wrong.ptt.kind = audio::PttKind::SerialDtr;  // and no port
    only(wrong, SettingsPage::Radio);
    wrong = good;
    wrong.recording = true;  // and no folder
    only(wrong, SettingsPage::Limits);
    wrong = good;
    wrong.monitor_save = true;  // and no folder
    only(wrong, SettingsPage::Monitor);
    wrong = good;
    wrong.host_port = 65535;  // and none left for the data
    only(wrong, SettingsPage::Tnc);
    wrong = good;
    wrong.host_address = "localhost";
    only(wrong, SettingsPage::Tnc);
    // Neither a callsign nor a sound device not chosen yet is a fault: starting asks for them.
    for (const std::string& fault : faultsIn({}))
        CHECK(fault.empty());
}

// A slow radio beside a card that is faster than assumed: what a station runs on can be saved, and
// what only the two together make too slow is said on both pages.
void theSharedTimes() {
    OperatorSettings settings = operatorOf("VE2ABC");
    settings.ptt = {.kind = audio::PttKind::SerialRts, .port = "/dev/cu.usbserial-10"};
    settings.input_latency_ms = settings.output_latency_ms = 10.0;
    settings.command_latency_ms = 1000.0;
    std::string error;
    // The slowest radio the fast card leaves room for.
    while (planStation(settings, error))
        settings.tx_delay_ms += 5.0;
    settings.tx_delay_ms -= 5.0;
    for (const std::string& fault : faultsIn(settings))
        CHECK(fault.empty());
    settings.input_latency_ms = settings.output_latency_ms = 60.0;
    CHECK(!planStation(settings, error));
    for (const SettingsPage page : kSettingsPages)
        CHECK(faultsIn(settings).at(indexOf(page)).empty() ==
              (page != SettingsPage::Audio && page != SettingsPage::Radio));
}

// The longest each page gets.
void theFullPages(Pictures& pictures) {
    OperatorSettings settings = operatorOf("VE2ABC");
    settings.rx_recovery_ms = 25.0;  // not the usual: the radio's times show
    settings.recording = settings.keep_open = true;
    settings.recording_folder = "/data/recordings";
    settings.duty_limit_pct = 50.0;
    settings.duty_longest_s = 120.0;
    theSettingsOf(pictures, settings, SettingsPage::Station, "60-settings-station");
    theSettingsOf(pictures, settings, SettingsPage::Audio, "61-settings-audio");
    theSettingsOf(pictures, settings, SettingsPage::Radio, "62-settings-vox");
    theSettingsOf(pictures, settings, SettingsPage::Limits, "63-settings-limits");
    settings.monitor_save = true;
    settings.monitor_folder = "/data/heard";
    theSettingsOf(pictures, settings, SettingsPage::Monitor, "69-settings-monitor");
    settings.received_folder = "/data/received";
    theSettingsOf(pictures, settings, SettingsPage::Tnc, "74-settings-tnc");
    settings.ptt = {.kind = audio::PttKind::SerialRts, .port = "/dev/cu.usbserial-10"};
    theSettingsOf(pictures, settings, SettingsPage::Radio, "64-settings-rts");
    settings.radio = "Icom IC-7300";
    theSettingsOf(pictures, settings, SettingsPage::Radio, "69-settings-rts-and-cat");
    // The line on an interface of its own.
    settings.cat_port = "/dev/cu.usbserial-20";
    theSettingsOf(pictures, settings, SettingsPage::Radio, "73-settings-two-ports");
    settings.cat_port.clear();
    settings.ptt.kind = audio::PttKind::Cat;
    settings.cat_lines = "high";
    theSettingsOf(pictures, settings, SettingsPage::Radio, "70-settings-cat");
    settings.command_latency_ms = 5000.0;
    theSettingsOf(pictures, settings, SettingsPage::Radio, "65-settings-radio-wrong");
    settings.command_latency_ms.reset();
    // One that cannot be asked whether it transmits, with every row there is.
    for (const rig::RadioModel& model : rig::radioModels())
        if (model.port == rig::RadioPort::Serial && model.unusable.empty() && model.keys_by_cat &&
            !model.tells_ptt)
            settings.radio = std::to_string(model.number);
    CHECK(!rig::findRadioModel(std::stoi(settings.radio))->tells_ptt);
    theSettingsOf(pictures, settings, SettingsPage::Radio, "72-settings-cannot-tell");
    settings.radio = "2";
    settings.ptt.port = "shack:4532";
    settings.cat_lines.clear();
    theSettingsOf(pictures, settings, SettingsPage::Radio, "71-settings-network-radio");
}

// A channel the input does not have: selected, and refused by the device.
void theMissingChannel(Pictures& pictures) {
    OperatorSettings settings = operatorOf("VE2ABC");
    settings.input_channel = 2;
    theSettingsOf(pictures, settings, SettingsPage::Audio, "98-settings-right-channel");
    SimulatedComputer computer(1);
    CHECK(!audio::hasInputChannel(2, 1, computer.refusal));
    CHECK(computer.refusal.find("channel 2") != std::string::npos);
    StationController station(settings, computer.machine());
    Desk desk(station, {});
    View view(desk, twoCards);
    // The settings of the picture before are still open.
    for (const bool down : {true, false}) {
        ImGui::GetIO().AddKeyEvent(ImGuiKey_Escape, down);
        pictures.settle(view);
    }
    CHECK(ImGui::GetTopMostPopupModal() == nullptr);
    desk.turnOn();
    CHECK(desk.refusal() == computer.refusal);
    pictures.take(view, "99-channel-refused");
    desk.toMonitor();
    CHECK(!desk.inMonitor() && desk.refusal() == computer.refusal);
}

// What a new operator sees: only what they must set.
void theFirstPages(Pictures& pictures) {
    theSettingsOf(pictures, {}, SettingsPage::Station, "66-settings-first");
    theSettingsOf(pictures, {}, SettingsPage::Audio, "67-settings-first-audio");
    theSettingsOf(pictures, {}, SettingsPage::Radio, "68-settings-first-radio");
}

}  // namespace

void theSettings(Pictures& pictures) {
    theFaultsPages();
    theSharedTimes();
    theSaving(pictures);
    theFullPages(pictures);
    theFirstPages(pictures);
    theMissingChannel(pictures);
}

}  // namespace ultra::app::gui

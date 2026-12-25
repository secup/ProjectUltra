#pragma once

// The settings window: a copy of the station's settings on a few pages, put in use only when the
// app layer takes them whole.

#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "app/gui/desk.hpp"
#include "app/gui/settings_faults.hpp"
#include "audio/sound_card.hpp"

namespace ultra::app::gui {

// What this computer has to reach a radio with.
struct Devices {
    audio::CardDevices cards;
    std::vector<std::string> ports;  // serial ones
};
// Lists them, opening none; nothing, and the error, when it cannot.
using DeviceLister = std::function<std::optional<Devices>(std::string&)>;

class SettingsPanel {
   public:
    explicit SettingsPanel(DeviceLister devices) : list_(std::move(devices)) {}

    void open(const OperatorSettings& settings, SettingsPage page);
    void draw(Desk& desk);

   private:
    void pages(const PageFaults& faults, const StationSnapshot& now);
    void fields(const StationSnapshot& now);
    void station();
    void sound();
    void limits();
    void monitor();
    void buttons(const PageFaults& faults, Desk& desk);
    void listDevices();

    DeviceLister list_;
    Devices devices_;
    OperatorSettings draft_;
    std::string error_;
    bool opening_ = false;
    SettingsPage page_ = SettingsPage::Station;
    std::optional<SettingsPage> turn_to_;  // the page the next frame shows, asked for by us
    // Whether each page's times show: from the start only where one is not the usual.
    bool sound_times_ = false;
    bool radio_times_ = false;
};

}  // namespace ultra::app::gui

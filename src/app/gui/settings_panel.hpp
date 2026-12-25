#pragma once

// The settings form: a copy of the station's settings, put in use only when the app layer takes
// them whole.

#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "app/gui/desk.hpp"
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

    void open(const OperatorSettings& settings);
    void draw(Desk& desk);

   private:
    void fields(const StationSnapshot& now);
    void listDevices();

    DeviceLister list_;
    Devices devices_;
    OperatorSettings draft_;
    std::string error_;
    bool opening_ = false;
};

}  // namespace ultra::app::gui

#pragma once

// The settings form: a copy of the station's settings, put in use only when the app layer takes
// them whole.

#include <functional>
#include <optional>
#include <string>
#include <utility>

#include "app/gui/desk.hpp"
#include "audio/sound_card.hpp"

namespace ultra::app::gui {

// Lists this computer's sound cards; none, and the error, when it cannot.
using DeviceLister = std::function<std::optional<audio::CardDevices>(std::string&)>;

class SettingsPanel {
   public:
    explicit SettingsPanel(DeviceLister devices) : list_(std::move(devices)) {}

    void open(const OperatorSettings& settings);
    void draw(Desk& desk);

   private:
    void fields();
    void listDevices();

    DeviceLister list_;
    audio::CardDevices devices_;
    OperatorSettings draft_;
    std::string error_;
    bool opening_ = false;
};

}  // namespace ultra::app::gui

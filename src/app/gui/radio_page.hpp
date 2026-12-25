#pragma once

// The settings window's page on the radio: what keys it, what CAT reaches, and the test of it
// (docs/design/app.md, Keying).

#include <optional>
#include <string>
#include <vector>

#include "app/gui/desk.hpp"
#include "app/gui/radio_chooser.hpp"
#include "app/operator_settings.hpp"

namespace ultra::app::gui {

class RadioPage {
   public:
    // The page is shown anew, on `settings`.
    void open(const OperatorSettings& settings);
    // `ports`: this computer's serial ports.
    void draw(OperatorSettings& draft, const std::vector<std::string>& ports, Desk& desk);

   private:
    void keying(OperatorSettings& draft, Desk& desk);
    void test(const OperatorSettings& draft, Desk& desk);
    void ask(const OperatorSettings& draft, Desk& desk);
    void timing(OperatorSettings& draft, std::optional<double> slowest_ms);

    RadioChooser chooser_;
    // Whether the rarely set times show: from the start only where one is not the usual.
    bool times_ = false;
    bool tested_ = false;  // since the page was opened: a result is this one's
    std::string refusal_;  // why no test began
};

}  // namespace ultra::app::gui

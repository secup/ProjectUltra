#pragma once

// The settings form's part on how the radio is keyed (docs/design/app.md, Keying).

#include <optional>
#include <string>
#include <vector>

#include "app/operator_settings.hpp"

namespace ultra::app::gui {

// `ports`: this computer's serial ports. `slowest_ms`: the longest a keying command has taken
// while the station last ran, if one was timed. `times`: whether the rarely set ones show.
void drawKeyingFields(OperatorSettings& draft, const std::vector<std::string>& ports,
                      std::optional<double> slowest_ms, bool& times);
// Whether those are all at their defaults.
bool usualKeyingTimes(const OperatorSettings& settings);

}  // namespace ultra::app::gui

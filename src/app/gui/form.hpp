#pragma once

// The rows of a settings form: a name on the left, its field on the right, in a two-column table.

#include <optional>
#include <string>
#include <vector>

namespace ultra::app::gui {

// Its rows go between the two; none do when it is not true.
bool beginForm(const char* id);
void endForm();
// A form under an "Advanced" bar that hides it, for what few operators ever set; `open`: whether it
// shows.
bool beginAdvanced(const char* id, bool& open);

// `tip`: one sentence under the mouse, where an operator could choose wrongly.
void formLabel(const char* text, const char* tip = nullptr);
// One of `offered`, or empty, shown as `unset`.
void formChoice(const char* text, std::string& chosen, const std::vector<std::string>& offered,
                const char* unset);
void formText(const char* text, std::string& value, const char* hint);
void formSwitch(const char* text, bool& on, const char* tip);
void formNumber(const char* text, double& value, const char* format);
void formWhole(const char* text, int& value);
// Milliseconds, beside their default; left out, they are that.
void formTime(const char* text, double& ms, double default_ms);
void formTime(const char* text, std::optional<double>& ms, double default_ms);
// A value that may be left out, `unset` saying what holds then; `first` is where it starts.
void formOptional(const char* text, std::optional<double>& value, const char* format, double first,
                  const char* unset);

}  // namespace ultra::app::gui

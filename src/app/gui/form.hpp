#pragma once

// The rows of a settings form: a name on the left, its field on the right, in a two-column table.

#include <optional>
#include <string>
#include <vector>

namespace ultra::app::gui {

// Its rows go between the two; none do when it is not true.
bool beginForm(const char* id);
void endForm();
// A form under a "Timing" bar that hides it, for what few operators ever set; `open`: whether it
// shows.
bool beginTiming(const char* id, bool& open);

void formLabel(const char* text);
// One of `offered`, or empty, shown as `unset`.
void formChoice(const char* text, std::string& chosen, const std::vector<std::string>& offered,
                const char* unset);
void formText(const char* text, std::string& value, const char* hint);
void formSwitch(const char* text, bool& on, const char* what);
void formNumber(const char* text, double& value, const char* format);
// Milliseconds, beside what they usually are; left out, they are that.
void formTime(const char* text, double& ms, double usual_ms);
void formTime(const char* text, std::optional<double>& ms, double first, const char* usual);
// A value that may be left out, `unset` saying what holds then; `first` is where it starts.
void formOptional(const char* text, std::optional<double>& value, const char* format, double first,
                  const char* unset);

}  // namespace ultra::app::gui

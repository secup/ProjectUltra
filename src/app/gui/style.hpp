#pragma once

// The window's look, and the few drawing helpers its panels share. Every length is in text
// heights (em), so the window scales with its font.

#include <imgui.h>
#include <string>

namespace ultra::app::gui {

namespace colour {
inline constexpr ImVec4 kQuiet{0.60F, 0.64F, 0.69F, 1.0F};
inline constexpr ImVec4 kGood{0.42F, 0.78F, 0.52F, 1.0F};
inline constexpr ImVec4 kWaiting{0.93F, 0.74F, 0.35F, 1.0F};
inline constexpr ImVec4 kBad{0.96F, 0.50F, 0.46F, 1.0F};
// What the station sends, in its pictures.
inline constexpr ImVec4 kSent{0.93F, 0.42F, 0.19F, 1.0F};
inline constexpr ImVec4 kFaultBack{0.55F, 0.13F, 0.12F, 1.0F};
inline constexpr ImVec4 kRefusalBack{0.30F, 0.24F, 0.12F, 1.0F};
// A picture's: where nothing is heard, the colour map's darkest, and the lines that measure it.
inline constexpr ImU32 kPictureBack = IM_COL32(8, 12, 32, 255);
inline constexpr ImU32 kPictureGrid = IM_COL32(150, 160, 175, 40);
}  // namespace colour

// `scale`: the display's, where the system leaves scaling to the program.
void setStyle(float scale);

float em(float heights);
// Where the current line's room ends, from the window's left. Asked at the line's start.
float rightEdge();

void quietText(const std::string& text);  // wrapped
void wrappedText(const std::string& text);
std::string fittedText(const std::string& text);  // as much as the room on its line shows
// A padded panel; no height: as high as what is in it. ImGui::EndChild() ends it either way.
bool beginPanel(const char* id, float height, float width = 0.0F);
// A panel's title.
void heading(const char* text);
// A strip across the window, or `width` of it, with a message on it, and a button, unless that is
// null; true when it was pressed.
bool stripWith(const char* button, const char* id, const std::string& text, const ImVec4& back,
               float width = 0.0F);
// One whose button, if it may be dismissed, does that.
bool strip(const char* id, const std::string& text, const ImVec4& back, bool dismissable);
// A label over the full-width field drawn next.
void fieldLabel(const char* text);

}  // namespace ultra::app::gui

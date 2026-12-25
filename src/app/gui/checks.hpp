#pragma once

// What ultra_gui checks of itself: no sound card and no port is opened, and no settings are read
// or saved.

namespace ultra::app::gui {

// Draws a few frames in memory. The program's exit code.
int selfTest();

// Opens the real window for a moment, reads back what this computer's renderer drew, and compares
// it with the same window drawn in memory. What the screen then shows it cannot tell. Says what it
// found. The program's exit code.
int checkWindow();

}  // namespace ultra::app::gui

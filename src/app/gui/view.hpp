#pragma once

// What the window shows, drawn anew each frame from the desk: no state of the station's is kept
// here (docs/design/app.md, The window).

#include "app/gui/desk.hpp"
#include "app/gui/log_panel.hpp"
#include "app/gui/settings_panel.hpp"

namespace ultra::app::gui {

class View {
   public:
    View(Desk& desk, DeviceLister devices);

    void draw();

    // A file dropped on the window: its path, to be queued or not.
    void dropped(const std::string& path) { desk_.form.file = path; }
    LogPanel& log() { return log_; }
    void openSettings() { settings_.open(desk_.station().settings()); }

   private:
    void warnings();
    void header();
    void controls();
    void call();
    void compose();
    void signal();
    void happened();

    Desk& desk_;
    LogPanel log_;
    SettingsPanel settings_;
};

}  // namespace ultra::app::gui

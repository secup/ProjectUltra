#pragma once

// What the window shows, drawn anew each frame from the desk: no state of the station's is kept
// here (docs/design/app.md, The window).

#include <optional>
#include <string>

#include "app/gui/desk.hpp"
#include "app/gui/dial_panel.hpp"
#include "app/gui/heard_panel.hpp"
#include "app/gui/log_panel.hpp"
#include "app/gui/monitor_panel.hpp"
#include "app/gui/settings_panel.hpp"

namespace ultra::app::gui {

class View {
   public:
    View(Desk& desk, DeviceLister devices);

    // `renderer`: the window's, which outlives the view.
    void draw(SDL_Renderer* renderer);

    // A file dropped on the window: its path, to be queued or not.
    void dropped(const std::string& path) { desk_.form.file = path; }
    LogPanel& log() { return log_; }
    HeardPanel& heard() { return heard_; }
    MonitorPanel& monitor() { return monitor_; }
    void openSettings(SettingsPage page = SettingsPage::Station) {
        settings_.open(desk_.station().settings(), page);
    }

   private:
    void warnings();
    void header();
    void firstStart();
    void body();
    void heardAudio(SDL_Renderer* renderer);
    void heardEdge(float height);
    void controls();
    void call();
    void compose();
    void signal();
    void happened();

    Desk& desk_;
    DialPanel dial_;
    HeardPanel heard_;
    std::optional<float> heard_em_;  // the height the operator gave the pictures
    LogPanel log_;
    MonitorPanel monitor_;
    SettingsPanel settings_;
};

}  // namespace ultra::app::gui

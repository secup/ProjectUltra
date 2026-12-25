#pragma once

// What the picture tests share: the window drawn in memory, and the computer it shows.

#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "app/gui/desk.hpp"
#include "app/gui/settings_panel.hpp"
#include "app/gui/view.hpp"
#include "app/gui/window.hpp"
#include "app/simulated_stations.hpp"
#include "check.hpp"

namespace ultra::app::gui {

inline std::optional<Devices> twoCards(std::string& /*error*/) {
    return Devices{.cards = {.capture = {"Built-in microphone", "USB Audio CODEC"},
                             .playback = {"Built-in speakers", "USB Audio CODEC"},
                             .capture_default = true,
                             .playback_default = true},
                   .ports = {"/dev/cu.usbserial-10", "/dev/cu.usbserial-11"}};
}

class Pictures {
   public:
    Pictures(Window& window, std::filesystem::path folder)
        : window_(window), folder_(std::move(folder)) {}

    void settle(View& view) {
        constexpr int kSettle = 4;  // a new panel finds its size over its first frames
        for (int k = 0; k < kSettle; ++k) {
            static_cast<void>(window_.listen(view));
            window_.draw(view);
        }
    }
    void take(View& view, const std::string& name) {
        settle(view);
        if (!folder_.empty()) CHECK(window_.savePicture(folder_ / (name + ".bmp")));
    }

   private:
    Window& window_;
    std::filesystem::path folder_;
};

// Runs the air until `done`, `desk` looking on as a window's would.
template <typename Done>
bool watch(SimulatedStations& on, Desk& desk, double seconds, Done done) {
    return on.runUntil(seconds, [&] {
        desk.update();
        return done();
    });
}

// Calls the operator is asked about, and the keying of the radio.
void theOperatorsPart(Pictures& pictures);
// The settings, one kind of keying after another; the last stays open.
void theKeying(Pictures& pictures);

}  // namespace ultra::app::gui

// ultra_gui: the operator's window on one station (docs/design/app.md, The window).
//
//   ultra_gui
//   ultra_gui --version
//   ultra_gui --self-test       draws a few frames in memory over a computer with no sound card
//   ultra_gui --check-window    opens the window for a moment and checks what its renderer draws

#include <exception>
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

#include "app/card.hpp"
#include "app/files.hpp"
#include "app/gui/checks.hpp"
#include "app/gui/desk.hpp"
#include "app/gui/view.hpp"
#include "app/gui/window.hpp"
#include "app/station_controller.hpp"
#include "app/version.hpp"
#include "audio/ptt.hpp"
#include "audio/sound_card.hpp"

namespace ultra::app::gui {

namespace {

std::optional<Devices> devicesHere(std::string& error) {
    std::optional<audio::CardDevices> cards = audio::listCardDevices(error);
    if (!cards) return std::nullopt;
    return Devices{.cards = std::move(*cards), .ports = audio::listSerialPorts()};
}

int run() {
    const std::filesystem::path folder = settingsFolder();
    const std::filesystem::path file = folder.empty() ? folder : folder / "station.settings";
    std::string error;
    StationController station(settingsAtStart(file, error), thisMachine());
    Desk desk(station, file);
    if (!error.empty())
        desk.refuse("The settings file was not taken, and saving replaces it: " + error);
    const std::unique_ptr<Window> window = Window::open(error);
    if (!window) {
        std::cerr << "ultra_gui: " << error << "\n";
        return 1;
    }
    View view(desk, devicesHere);
    while (!desk.closed()) {
        if (window->listen(view)) desk.close();
        desk.update();
        window->keepAwake(station.snapshot().power != Power::Off);
        window->draw(view);
    }
    return 0;
}

}  // namespace

}  // namespace ultra::app::gui

int main(int argc, char** argv) {
    try {
        if (argc == 1) return ultra::app::gui::run();
        const std::string_view asked = argc == 2 ? argv[1] : "";
        if (asked == "--self-test") return ultra::app::gui::selfTest();
        if (asked == "--check-window") return ultra::app::gui::checkWindow();
        if (asked == "--version") {
            std::cout << "ultra_gui " << ultra::app::version() << "\n";
            return 0;
        }
        std::cerr << "usage: ultra_gui [--version | --self-test | --check-window]\n";
        return 2;
    } catch (const std::exception& failure) {
        std::cerr << "ultra_gui: " << failure.what() << "\n";
        return 1;
    }
}

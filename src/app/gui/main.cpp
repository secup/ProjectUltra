// ultra_gui: the operator's window on one station (docs/design/app.md, The window).
//
//   ultra_gui
//   ultra_gui --version
//   ultra_gui --self-test    draws a few frames in memory over a computer with no sound card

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

int selfTest() {
    Machine no_card{.threading = engine::Threading::Inline,
                    .open = [](const audio::SoundCardConfig&, audio::CardCallback&,
                               std::string& error) -> std::unique_ptr<Card> {
                        error = "there is no sound card";
                        return nullptr;
                    },
                    .seed = [] { return std::uint64_t{1}; }};
    OperatorSettings settings;
    settings.callsign = "N0CALL";
    StationController station(settings, std::move(no_card));
    Desk desk(station, {});
    std::string error;
    const std::unique_ptr<Window> window = Window::open(Canvas{}, error);
    if (!window) {
        std::cerr << "ultra_gui: " << error << "\n";
        return 1;
    }
    View view(desk, [](std::string&) { return std::optional(Devices{}); });
    desk.turnOn();
    const bool refused = desk.refusal() == "there is no sound card";
    constexpr int kFrames = 5;
    for (int k = 0; k < kFrames; ++k) {
        if (k == 2) view.openSettings();
        static_cast<void>(window->listen(view));
        desk.update();
        window->draw(view);
    }
    desk.close();
    return refused && desk.closed() ? 0 : 1;
}

}  // namespace

}  // namespace ultra::app::gui

int main(int argc, char** argv) {
    try {
        if (argc == 1) return ultra::app::gui::run();
        const std::string_view asked = argc == 2 ? argv[1] : "";
        if (asked == "--self-test") return ultra::app::gui::selfTest();
        if (asked == "--version") {
            std::cout << "ultra_gui " << ultra::app::version() << "\n";
            return 0;
        }
        std::cerr << "usage: ultra_gui [--version | --self-test]\n";
        return 2;
    } catch (const std::exception& failure) {
        std::cerr << "ultra_gui: " << failure.what() << "\n";
        return 1;
    }
}

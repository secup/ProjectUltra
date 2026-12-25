#include "app/gui/checks.hpp"

#include <cmath>
#include <cstdint>
#include <iostream>
#include <memory>
#include <optional>
#include <string>

#include "app/card.hpp"
#include "app/gui/desk.hpp"
#include "app/gui/frame.hpp"
#include "app/gui/view.hpp"
#include "app/gui/window.hpp"
#include "app/station_controller.hpp"

namespace ultra::app::gui {

namespace {

constexpr int kFrames = 5;  // a new panel finds its size over its first ones
// Two renderers round a letter's edge apart, never a whole area.
constexpr double kMostDiffering = 0.02;

Machine noCard() {
    return {.threading = engine::Threading::Inline,
            .open = [](const audio::SoundCardConfig&, audio::CardCallback&,
                       std::string& error) -> std::unique_ptr<Card> {
                error = "there is no sound card";
                return nullptr;
            },
            .seed = [] { return std::uint64_t{1}; }};
}

std::optional<Devices> noDevices(std::string& /*error*/) {
    return Devices{};
}

// The window of a station that is off, as it first comes up.
std::optional<Frame> frameOf(Window& window, std::string& error) {
    StationController station(OperatorSettings{}, noCard());
    Desk desk(station, {});
    View view(desk, noDevices);
    for (int k = 1; k < kFrames; ++k) {
        static_cast<void>(window.listen(view));
        desk.update();
        window.draw(view);
    }
    return window.drawAndRead(view, error);
}

// The one on the screen is closed again before the other is drawn.
std::optional<Frame> frameOnScreen(std::string& error) {
    const std::unique_ptr<Window> window = Window::open(error);
    return window ? frameOf(*window, error) : std::nullopt;
}

std::optional<Frame> sameInMemory(const Frame& shown, std::string& error) {
    const auto points = [&shown](int pixels) {
        return static_cast<int>(std::lround(static_cast<float>(pixels) / shown.scale));
    };
    const std::unique_ptr<Window> window = Window::open(
        Canvas{.width = points(shown.width), .height = points(shown.height), .scale = shown.scale},
        error);
    return window ? frameOf(*window, error) : std::nullopt;
}

}  // namespace

int selfTest() {
    OperatorSettings settings;
    settings.callsign = "N0CALL";
    settings.capture = settings.playback = "none";
    StationController station(settings, noCard());
    Desk desk(station, {});
    std::string error;
    const std::unique_ptr<Window> window = Window::open(Canvas{}, error);
    if (!window) {
        std::cerr << "ultra_gui: " << error << "\n";
        return 1;
    }
    View view(desk, noDevices);
    desk.turnOn();
    const bool refused = desk.refusal() == "there is no sound card";
    for (int k = 0; k < kFrames; ++k) {
        if (k == 2) view.openSettings();
        static_cast<void>(window->listen(view));
        desk.update();
        window->draw(view);
    }
    const std::optional<Frame> frame = window->drawAndRead(view, error);
    desk.close();
    return refused && desk.closed() && frame && !isOneColour(*frame) ? 0 : 1;
}

int checkWindow() {
    std::string error;
    const std::optional<Frame> shown = frameOnScreen(error);
    if (!shown) {
        std::cout << "window check FAILED: " << error << "\n";
        return 1;
    }
    std::cout << "renderer " << shown->renderer << ", " << shown->width << " x " << shown->height
              << " pixels, " << shown->scale << " to a point\n";
    if (mayStayBlack(shown->renderer)) {
        std::cout << "window check FAILED: with this renderer the window may stay black, however "
                     "right the picture it draws\n";
        return 1;
    }
    if (isOneColour(*shown)) {
        std::cout << "window check FAILED: the renderer draws one colour\n";
        return 1;
    }
    const std::optional<Frame> expected = sameInMemory(*shown, error);
    if (!expected) {
        std::cout << "window check FAILED: nothing to compare with: " << error << "\n";
        return 1;
    }
    const double differing = differingShare(*shown, *expected);
    std::cout << differing * 100.0
              << " % of its areas differ from the same window drawn in memory (" << expected->width
              << " x " << expected->height << ")\n";
    const bool same = differing <= kMostDiffering;
    std::cout << (same ? "window check passed: the renderer draws the right picture. Whether the "
                         "screen shows it, only a look tells\n"
                       : "window check FAILED: the renderer draws another picture\n");
    return same ? 0 : 1;
}

}  // namespace ultra::app::gui

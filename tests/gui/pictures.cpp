// The window in each of its main states, drawn in memory over two simulated stations:
//
//   gui_pictures [DIR]    with DIR, each state's picture is left there as a BMP

#include <cstdint>
#include <exception>
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "app/gui/desk.hpp"
#include "app/gui/view.hpp"
#include "app/gui/window.hpp"
#include "app/simulated_stations.hpp"
#include "app/words.hpp"
#include "base/splitmix64.hpp"
#include "check.hpp"

namespace ultra::app::gui {

namespace {

std::optional<audio::CardDevices> twoCards(std::string& /*error*/) {
    return audio::CardDevices{.capture = {"Built-in microphone", "USB Audio CODEC"},
                              .playback = {"Built-in speakers", "USB Audio CODEC"},
                              .capture_default = true,
                              .playback_default = true};
}

class Pictures {
   public:
    Pictures(Window& window, std::filesystem::path folder)
        : window_(window), folder_(std::move(folder)) {}

    void take(View& view, const std::string& name) {
        constexpr int kSettle = 4;  // a new panel finds its size over its first frames
        for (int k = 0; k < kSettle; ++k) {
            static_cast<void>(window_.listen(view));
            window_.draw(view);
        }
        if (!folder_.empty()) CHECK(window_.savePicture(folder_ / (name + ".bmp")));
    }

   private:
    Window& window_;
    std::filesystem::path folder_;
};

// Bytes compression cannot shorten: a call long enough to be seen in each of its states.
std::vector<std::uint8_t> fileOf(std::size_t bytes) {
    std::vector<std::uint8_t> file(bytes);
    std::uint64_t state = 1;
    for (std::uint8_t& byte : file)
        byte = static_cast<std::uint8_t>(splitmix64Next(state) >> 56);
    return file;
}

StationState stateOf(const StationController& station) {
    return headlineOf(station.snapshot(), station.settings().take_calls).state;
}

void theCaller(SimulatedStations& on, Pictures& pictures) {
    Desk desk(on.a, {});
    View view(desk, twoCards);
    pictures.take(view, "1-listening");
    desk.form.to = "W1AW";
    desk.form.text = "Good morning from the coast. The band opened about an hour ago.";
    desk.queueText();
    std::string error;
    CHECK(on.a.sendFile("W1AW", "log.txt", fileOf(24'000), error));
    desk.call();
    CHECK(desk.refusal().empty());
    pictures.take(view, "2-calling");
    CHECK(on.runUntil(60.0, [&on] { return stateOf(on.a) == StationState::Transmitting; }));
    pictures.take(view, "3-transmitting");
    CHECK(on.runUntil(90.0, [&on] { return stateOf(on.a) == StationState::InContact; }));
    pictures.take(view, "4-in-contact");
    desk.close();
    pictures.take(view, "5-closing");
    CHECK(on.runUntil(300.0, [&desk] { return desk.closed(); }));
    CHECK(on.runUntilIdle(300.0));
}

// The log's actions, over entries of every kind.
void theLog(Pictures& pictures) {
    SimulatedStations on;
    Desk desk(on.a, {});
    View view(desk, twoCards);
    std::string error;
    CHECK(on.b.sendText("VE2ABC", "Copy you well here, five by nine.", error));
    CHECK(on.b.call("VE2ABC", error) && on.runUntilIdle(300.0));
    CHECK(on.a.sendText("W1AW", "Good evening.", error));
    CHECK(on.a.call("W1AW", error) && on.runUntilIdle(300.0));
    CHECK(on.a.sendText("W1AW", "The antenna is up again.", error));
    CHECK(on.a.sendFile("K1ABC", "schedule.txt", fileOf(900), error));
    CHECK(on.a.sendText("K1ABC", "Call me after the net.", error));
    const std::vector<std::uint64_t> queued = on.a.log().queued();
    pictures.take(view, "20-queued");
    view.log().choose(queued.front());
    pictures.take(view, "21-one-chosen");
    view.log().chooseAlso(queued.back());
    view.log().chooseAlso(on.a.log().finished().back());
    pictures.take(view, "22-three-chosen");
    CHECK(on.a.call("W1AW", error));
    desk.remove(queued);
    pictures.take(view, "23-refused");
    CHECK(on.a.log().queued() == queued);
    desk.dismiss();
    CHECK(on.runUntilIdle(300.0));
    std::vector<std::uint64_t> all = on.a.log().queued();
    for (const std::uint64_t id : on.a.log().finished())
        all.push_back(id);
    view.log().remove(desk, all);
    pictures.take(view, "24-asked");
    CHECK(on.a.log().entries().size() == 5);
}

void theCalled(SimulatedStations& on, Pictures& pictures) {
    std::string error;
    CHECK(on.a.start(error));
    const std::string message =
        "Thanks for the call. The weather here is clear and the noise is "
        "low tonight at the caf\xC3\xA9, so 80 m should hold well past midnight.";
    CHECK(on.a.sendText("W1AW", message, error));
    CHECK(on.a.sendFile("W1AW", "schedule for the week.txt", std::vector<std::uint8_t>(900, 'y'),
                        error));
    CHECK(on.a.call("W1AW", error));
    CHECK(on.runUntil(60.0, [&on] { return stateOf(on.b) != StationState::Listening; }));
    CHECK(on.runUntilIdle(300.0));
    Desk desk(on.b, {});
    View view(desk, twoCards);
    const std::uint64_t file = on.b.log().entries().back().id;
    CHECK(file != 0);
    view.log().choose(file);
    pictures.take(view, "6-file-received");
    view.log().choose(file - 1);
    pictures.take(view, "7-message-received");
    on.b_computer.fault = "the sound card is gone (unplugged, or taken by another program)";
    on.b.update();
    desk.form.to = "NOT A CALL";
    desk.queueText();
    pictures.take(view, "8-fault");
    view.openSettings();
    pictures.take(view, "9-settings");
}

int run(const std::filesystem::path& folder) {
    std::string error;
    const std::unique_ptr<Window> window = Window::open(Screen::None, error);
    if (!window) {
        std::cerr << "gui_pictures: " << error << "\n";
        return 1;
    }
    Pictures pictures(*window, folder);
    theLog(pictures);
    SimulatedStations on;
    theCaller(on, pictures);
    theCalled(on, pictures);
    return test::registry().failures == 0 ? 0 : 1;
}

}  // namespace

}  // namespace ultra::app::gui

int main(int argc, char** argv) {
    try {
        return ultra::app::gui::run(argc > 1 ? argv[1] : "");
    } catch (const std::exception& failure) {
        std::cerr << "gui_pictures: " << failure.what() << "\n";
        return 1;
    }
}

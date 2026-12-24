// The window in each of its main states, drawn in memory over two simulated stations:
//
//   gui_pictures [usual|least|double [DIR]]
//
// at the window's usual size, its least, or the usual at two pixels to a point; with DIR, each
// state's picture is left there as a BMP.

#include <algorithm>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "app/gui/desk.hpp"
#include "app/gui/view.hpp"
#include "app/gui/window.hpp"
#include "app/heard_signals.hpp"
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

// Runs the air until `done`, `desk` looking on as a window's would.
template <typename Done>
bool watch(SimulatedStations& on, Desk& desk, double seconds, Done done) {
    return on.runUntil(seconds, [&] {
        desk.update();
        return done();
    });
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
    CHECK(watch(on, desk, 60.0, [&on] { return stateOf(on.a) == StationState::Transmitting; }));
    CHECK(!watch(on, desk, 1.5, [] { return false; }));
    pictures.take(view, "3-transmitting");
    CHECK(watch(on, desk, 90.0, [&on] { return stateOf(on.a) == StationState::InContact; }));
    pictures.take(view, "4-in-contact");
    desk.close();
    pictures.take(view, "5-closing");
    CHECK(watch(on, desk, 300.0, [&desk] { return desk.closed(); }));
    CHECK(on.runUntilIdle(300.0));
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

// The called station while a file comes in: OFDM in the band's edges, its own answers between.
void theReceiver(Band band, Pictures& pictures, const std::string& name) {
    SimulatedStations on(band);
    Desk desk(on.b, {});
    View view(desk, twoCards);
    std::string error;
    CHECK(on.a.sendFile("W1AW", "log.txt", fileOf(band == Band::Wide ? 24'000 : 6'000), error));
    CHECK(on.a.call("W1AW", error));
    CHECK(watch(on, desk, 60.0, [&on] { return stateOf(on.b) == StationState::InContact; }));
    // Until a burst has filled the last three seconds.
    const auto carries = [&desk](std::uint64_t lines_ago) {
        const Spectrum& heard = desk.spectrum();
        constexpr auto kMiddle = static_cast<std::size_t>(kChannelCentreHz / kSpectrumBinHz);
        return heard.count() > lines_ago &&
               heard.line(heard.count() - 1 - lines_ago).levels.at(kMiddle) > 6.0F;
    };
    CHECK(watch(on, desk, 90.0, [&carries] {
        for (std::uint64_t ago = 0; ago < 60; ago += 4)
            if (!carries(ago)) return false;
        return true;
    }));
    pictures.take(view, name);
    view.waterfall().show(false);
    pictures.take(view, name + "-hidden");
}

// Audio of our own making, straight from a card.
void hearing(Pictures& pictures, const std::string& name, std::span<const float> audio) {
    SimulatedComputer computer(1);
    StationController station(operatorOf("VE2ABC"), computer.machine());
    Desk desk(station, {});
    View view(desk, twoCards);
    desk.turnOn();
    std::vector<float> played(480);
    for (; audio.size() >= played.size(); audio = audio.subspan(played.size())) {
        computer.period(audio.first(played.size()), played);
        desk.update();
    }
    pictures.take(view, name);
}

void theAir(Pictures& pictures) {
    std::vector<float> audio = noiseOf(14.0, 0.01);
    addTone(audio, 1000.0, 0.002);  // as strong as the noise in 480 Hz
    addTone(audio, 2200.0, 0.02);
    const auto second = [&audio](double at) {
        return std::span(audio).subspan(static_cast<std::size_t>(samplesFromSeconds(at)), 48'000);
    };
    addSweep(second(9.0), 300.0, 2700.0, 0.05);
    addSweep(second(10.0), 2700.0, 300.0, 0.05);
    hearing(pictures, "12-carriers-and-chirps", audio);
    for (float& sample : audio)
        sample = std::clamp(sample * 40.0F, -1.0F, 1.0F);
    hearing(pictures, "13-too-loud", audio);
    std::ranges::fill(std::span(audio).last(audio.size() / 3), 0.0F);
    hearing(pictures, "14-no-sound", audio);
}

Canvas canvasOf(std::string_view size) {
    if (size == "usual") return {};
    if (size == "least") return {.width = 1000, .height = 640};
    if (size == "double") return {.scale = 2.0F};
    throw std::invalid_argument("no such size: " + std::string(size));
}

int run(const Canvas& canvas, const std::filesystem::path& folder) {
    std::string error;
    const std::unique_ptr<Window> window = Window::open(canvas, error);
    if (!window) {
        std::cerr << "gui_pictures: " << error << "\n";
        return 1;
    }
    Pictures pictures(*window, folder);
    SimulatedStations on;
    theCaller(on, pictures);
    theReceiver(Band::Wide, pictures, "10-receiving");
    theReceiver(Band::Narrow, pictures, "11-receiving-500-hz");
    theAir(pictures);
    theCalled(on, pictures);  // last: it leaves the settings open
    return test::registry().failures == 0 ? 0 : 1;
}

}  // namespace

}  // namespace ultra::app::gui

int main(int argc, char** argv) {
    try {
        return ultra::app::gui::run(ultra::app::gui::canvasOf(argc > 1 ? argv[1] : "usual"),
                                    argc > 2 ? argv[2] : "");
    } catch (const std::exception& failure) {
        std::cerr << "gui_pictures: " << failure.what() << "\n";
        return 1;
    }
}

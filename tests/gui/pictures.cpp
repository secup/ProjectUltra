// The window in each of its main states, drawn in memory over two simulated stations:
//
//   gui_pictures [usual|least|double [DIR]]
//
// at the window's usual size, its least, or the usual at two pixels to a point; with DIR, each
// state's picture is left there as a BMP.

#include "gui/pictures.hpp"

#include <algorithm>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <imgui.h>
#include <iostream>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "app/heard_signals.hpp"
#include "app/words.hpp"
#include "check.hpp"

namespace ultra::app::gui {

namespace {

StationState stateOf(const StationController& station) {
    return headlineOf(station.snapshot(), station.answering()).state;
}

void theCaller(SimulatedStations& on, Pictures& pictures) {
    Desk desk(on.a, {});
    View view(desk, twoCards);
    pictures.take(view, "1-listening");
    desk.form.to = "W1AW";
    desk.form.text = "Good morning from the coast. The band opened about an hour ago.";
    desk.queueText();
    std::string error;
    CHECK(on.a.sendFile("W1AW", "log.txt", incompressible(24'000), error));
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
    CHECK(on.a.sendFile("K1ABC", "schedule.txt", incompressible(900), error));
    CHECK(on.a.sendText("K1ABC", "Call me after the net.", error));
    const std::vector<std::uint64_t> queued = on.a.log().queued();
    desk.form.to = "W1AW";  // heard just now: the next call's time is known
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
    view.log().offerFolder("received");  // not this computer's own, which names its user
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
    CHECK(on.a.sendFile("W1AW", "log.txt", incompressible(band == Band::Wide ? 24'000 : 6'000),
                        error));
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
    view.heard().show(false);
    pictures.take(view, name + "-hidden");
}

bool newestIs(const Desk& desk, Sound sound, std::uint64_t lines) {
    const Spectrum& spectrum = desk.spectrum();
    if (spectrum.count() < lines) return false;
    for (std::uint64_t ago = 1; ago <= lines; ++ago)
        if (spectrum.line(spectrum.count() - ago).sound != sound) return false;
    return true;
}

// A station in the middle of a file's burst, and the other just after its acknowledgement.
void theSender(Band band, Pictures& pictures, const std::string& name) {
    SimulatedStations on(band);
    Desk desk(on.a, {});
    Desk other(on.b, {});
    View view(desk, twoCards);
    View others(other, twoCards);
    std::string error;
    CHECK(on.a.sendFile("W1AW", "log.txt", incompressible(band == Band::Wide ? 24'000 : 6'000),
                        error));
    CHECK(on.a.call("W1AW", error));
    const auto both = [&](auto done) {
        return watch(on, desk, 120.0, [&] {
            other.update();
            return done();
        });
    };
    // The second burst of data, two seconds in.
    CHECK(both([&] { return on.b.constellation().latest() != nullptr; }));
    CHECK(both([&] { return newestIs(desk, Sound::Received, 1); }));
    CHECK(both([&] { return newestIs(desk, Sound::Sent, 40); }));
    pictures.take(view, name + "-sending");
    CHECK(both([&] { return newestIs(other, Sound::Sent, 2); }));
    CHECK(both([&] { return newestIs(other, Sound::Received, 6); }));
    pictures.take(others, name + "-after-its-answer");
}

// A call on a channel too poor for OFDM: the called station while its data comes in, then both.
void theRobustCall(Pictures& pictures) {
    SimulatedStations on(Band::Wide, {.snr_db = -6.0});
    Desk desk(on.a, {});
    Desk other(on.b, {});
    View view(desk, twoCards);
    View others(other, twoCards);
    std::string error;
    CHECK(on.a.sendText("W1AW", "Weak here, but every word comes through.", error));
    CHECK(on.a.call("W1AW", error));
    const auto both = [&](double seconds, auto done) {
        return watch(on, desk, seconds, [&] {
            other.update();
            return done();
        });
    };
    CHECK(both(120.0, [&] { return stateOf(on.b) == StationState::InContact; }));
    CHECK(!both(10.0, [] { return false; }));
    CHECK(on.b.constellation().latest() == nullptr);
    pictures.take(others, "37-not-ofdm");
    CHECK(both(300.0, [&] { return on.a.log().entry(0).progress == Progress::Delivered; }));
    pictures.take(view, "42-robust-caller");
    pictures.take(others, "43-robust-called");
}

// A caller whose dial is far off, though not too far to be heard.
void theRetuning(Pictures& pictures) {
    SimulatedStations on(Band::Wide, {.dial_hz = -62.0});
    Desk desk(on.b, {});
    View view(desk, twoCards);
    std::string error;
    CHECK(on.a.call("W1AW", error));
    CHECK(watch(on, desk, 60.0, [&on] { return stateOf(on.b) == StationState::InContact; }));
    pictures.take(view, "44-retune");
}

// What the called station shows once `wanted` holds of the newest OFDM member, others before it.
struct Received {
    const char* name;
    Between between;
    Band band = Band::Wide;
    bool (*wanted)(const engine::MemberPoints& member);
};

void theConstellation(Pictures& pictures, const Received& picture) {
    SimulatedStations on(picture.band, picture.between);
    Desk desk(on.b, {});
    View view(desk, twoCards);
    std::string error;
    CHECK(on.a.sendFile("W1AW", "log.txt", incompressible(24'000), error));
    CHECK(on.a.call("W1AW", error));
    constexpr int kOthers = 3;
    int members = 0;
    SampleTime last = 0;
    CHECK(watch(on, desk, 300.0, [&] {
        const engine::MemberPoints* const member = on.b.constellation().latest();
        if (member == nullptr || member->end == last) return false;
        last = member->end;
        return ++members > kOthers && picture.wanted(*member);
    }));
    CHECK(!watch(on, desk, 0.3, [] { return false; }));  // until it has come up
    pictures.take(view, picture.name);
}

template <Modulation kModulation>
bool decodedOn(const engine::MemberPoints& member) {
    return member.decoded && member.modulation == kModulation;
}

void theConstellations(Pictures& pictures) {
    const Received all[]{
        {.name = "30-qpsk", .between = {.snr_db = 9.0}, .wanted = decodedOn<Modulation::Qpsk>},
        {.name = "31-8psk", .between = {.snr_db = 12.0}, .wanted = decodedOn<Modulation::Psk8>},
        {.name = "32-16qam", .between = {.snr_db = 19.0}, .wanted = decodedOn<Modulation::Qam16>},
        {.name = "33-64qam", .between = {.snr_db = 28.0}, .wanted = decodedOn<Modulation::Qam64>},
        {.name = "34-fading",
         .between = {.snr_db = 12.0, .fading = sim::kItuGood},
         .wanted = [](const engine::MemberPoints& member) { return member.decoded; }},
        {.name = "35-500-hz",
         .between = {.snr_db = 20.0},
         .band = Band::Narrow,
         .wanted = [](const engine::MemberPoints& member) { return member.decoded; }},
        {.name = "36-not-decoded",
         .between = {.snr_db = 12.0, .fading = sim::kItuModerate},
         .wanted = [](const engine::MemberPoints& member) { return !member.decoded; }}};
    for (const Received& picture : all)
        theConstellation(pictures, picture);
}

// Where the mouse finds the edge under the received audio; none, 0.
float edgeUnder(Pictures& pictures, View& view) {
    ImGuiIO& io = ImGui::GetIO();
    const float step = ImGui::GetStyle().ItemSpacing.y / 2.0F;
    const int steps = static_cast<int>(io.DisplaySize.y / step);
    for (int k = steps / 5; k < steps * 9 / 10; ++k) {
        const float y = static_cast<float>(k) * step;
        io.AddMousePosEvent(io.DisplaySize.x / 2.0F, y);
        pictures.settle(view);
        if (ImGui::GetMouseCursor() == ImGuiMouseCursor_ResizeNS) return y;
    }
    return 0.0F;
}

// The operator drags the picture's edge as far down as it goes, then clicks it back.
void theDrag(Pictures& pictures) {
    SimulatedComputer computer(1);
    StationController station(operatorOf("VE2ABC"), computer.machine());
    Desk desk(station, {});
    View view(desk, twoCards);
    ImGuiIO& io = ImGui::GetIO();
    const float x = io.DisplaySize.x / 2.0F;
    const auto button = [&](bool down) {
        io.AddMouseButtonEvent(ImGuiMouseButton_Left, down);
        pictures.settle(view);
    };
    const float at = edgeUnder(pictures, view);
    CHECK(at > 0.0F);
    button(true);
    io.AddMousePosEvent(x, io.DisplaySize.y);
    pictures.settle(view);
    button(false);
    pictures.take(view, "15-dragged");
    const float down = edgeUnder(pictures, view);
    CHECK(down > at + ImGui::GetFontSize());
    io.MouseDoubleClickTime = 10.0F;  // however slowly these frames go by
    for (const bool pressed : {true, false, true, false})
        button(pressed);
    CHECK_NEAR(edgeUnder(pictures, view), at, 1.0);
    io.AddMousePosEvent(0.0F, 0.0F);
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
    theLog(pictures);
    theOperatorsPart(pictures);
    theMonitor(pictures);
    theRadio(pictures);
    SimulatedStations on;
    theCaller(on, pictures);
    theReceiver(Band::Wide, pictures, "10-receiving");
    theReceiver(Band::Narrow, pictures, "11-receiving-500-hz");
    theSender(Band::Wide, pictures, "40-wide");
    theSender(Band::Narrow, pictures, "41-500-hz");
    theRobustCall(pictures);
    theRetuning(pictures);
    theConstellations(pictures);
    theAir(pictures);
    theDrag(pictures);
    theCalled(on, pictures);  // near the last: it leaves the settings open
    theSettings(pictures);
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

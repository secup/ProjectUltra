// What the window's fields and buttons do, without a window.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "app/gui/desk.hpp"
#include "app/settings_file.hpp"
#include "check.hpp"
#include "heard_signals.hpp"
#include "scratch.hpp"
#include "simulated_stations.hpp"

namespace ultra::app::gui {

ULTRA_TEST(whatIsQueuedLeavesItsFieldAndARefusalKeepsIt) {
    SimulatedStations on;
    Desk desk(on.a, {});
    desk.form.text = "hello";
    desk.queueText();
    CHECK(!desk.refusal().empty() && desk.form.text == "hello");  // no station to send it to
    desk.form.to = "w1aw";
    desk.queueText();
    CHECK(desk.refusal().empty() && desk.form.text.empty() &&
          desk.queuedForCall() == "1 item goes with the next call");

    const ScratchFile file("ultra_desk_note.txt");
    desk.form.file = pathText(file.path());
    desk.queueFile();
    CHECK(desk.refusal().starts_with("there is no file at") && !desk.form.file.empty());
    file.write("a note");
    desk.queueFile();
    CHECK(desk.refusal().empty() && desk.form.file.empty() &&
          desk.queuedForCall() == "2 items go with the next call");
    CHECK(on.a.log().entry(1).content.name == "ultra_desk_note.txt");
    desk.form.to = "VE3XYZ";
    CHECK(desk.queuedForCall().empty());
}

// One call's stream holds 16 MiB: the desk says what the next call really takes.
ULTRA_TEST(whatOneCallCannotHoldIsSaidToWait) {
    SimulatedComputer computer(1);
    StationController station(operatorOf("VE2ABC"), computer.machine());
    Desk desk(station, {});
    desk.form.to = "W1AW";
    std::string error;
    const std::vector<std::uint8_t> file(std::size_t{9} << 20);
    CHECK(station.sendFile("W1AW", "one.bin", file, error));
    CHECK(station.sendFile("W1AW", "two.bin", file, error));
    CHECK(station.sendText("W1AW", "after them", error));
    CHECK(desk.queuedForCall() == "1 item goes with the next call, 2 with a later one");
    // The call carries just that one, and no longer counts it for the next.
    CHECK(station.start(error) && station.call("W1AW", error));
    const std::vector<std::uint64_t> queued = station.log().queued();
    CHECK(station.outbox().underWay(station.log().entry(queued[0])) &&
          !station.outbox().underWay(station.log().entry(queued[1])));
    CHECK(desk.queuedForCall() == "2 items go with the next call");
}

// A loud input that clips, then the station turned off and on with another, 60 dB quieter:
// within a second nothing is left of the first.
ULTRA_TEST(anotherInputIsMeasuredAfresh) {
    SimulatedComputer computer(1);
    StationController station(operatorOf("VE2ABC"), computer.machine());
    Desk desk(station, {});
    const auto hear_noise = [&](double seconds, double sigma) {
        std::vector<float> audio = noiseOf(seconds, sigma);
        std::vector<float> played(480);
        for (std::size_t at = 0; at + played.size() <= audio.size(); at += played.size()) {
            const std::span<float> period = std::span(audio).subspan(at, played.size());
            for (float& sample : period)
                sample = std::clamp(sample, -1.0F, 1.0F);
            computer.period(period, played);
            desk.update();
        }
    };
    const auto middle_level = [&desk] {
        return desk.spectrum().average().at(
            static_cast<std::size_t>(kChannelCentreHz / kSpectrumBinHz));
    };
    desk.turnOn();
    hear_noise(3.0, 0.5);
    CHECK(desk.level().clipping());
    CHECK_NEAR(middle_level(), 0.0, 3.0);
    station.stopAtOnce();
    desk.turnOn();
    const std::uint64_t before = desk.spectrum().count();
    hear_noise(1.0, 0.0005);
    CHECK(desk.spectrum().count() > before);
    CHECK(!desk.level().clipping() && desk.level().peakDb().value_or(0.0) < -45.0);
    CHECK_NEAR(middle_level(), 0.0, 3.0);
}

ULTRA_TEST(onlyWhatWouldBeLostIsAskedAbout) {
    SimulatedStations on;
    Desk desk(on.a, {});
    std::string error;
    for (const char* text : {"one", "two"})
        CHECK(on.a.sendText("W1AW", text, error));
    const std::vector<std::uint64_t> queued = on.a.log().queued();
    CHECK(desk.questionBefore({queued[0]}).empty());
    CHECK(desk.questionBefore(queued) == "2 queued entries will not be sent.");
    CHECK(on.a.call("W1AW", error));
    CHECK(desk.questionBefore(queued).empty());  // refused, not asked
    desk.remove(queued);
    CHECK(desk.refusal().ends_with("hang up first"));
    CHECK(on.runUntilIdle(300.0));
    CHECK(desk.questionBefore(queued).empty() && desk.sentOf(queued) == queued);
    desk.sendAgain(queued);
    CHECK(desk.refusal().empty() && on.a.log().queued().size() == 2);
    desk.removeQueued();
    desk.remove(queued);
    CHECK(!on.runUntil(0.05, [] { return false; }));  // until the station has let go of them
    CHECK(on.a.log().entries().empty());
    const Desk other(on.b, {});
    CHECK(other.sentOf(on.b.log().finished()).empty());
    CHECK(other.questionBefore(on.b.log().finished()) ==
          "2 received entries are lost, but for what you saved.");
}

ULTRA_TEST(acceptedSettingsAreKeptAndRefusedOnesAreNot) {
    const ScratchFile file("ultra_desk.settings");
    SimulatedComputer computer(1);
    StationController station(operatorOf("VE2ABC"), computer.machine());
    Desk desk(station, file.path());
    std::string error;
    desk.setBand(Band::Narrow);
    desk.setAnswering(session::Answering::Off);
    auto kept = loadSettings(file.path(), error);
    CHECK(kept && kept->band == Band::Narrow && kept->answering == session::Answering::Off);
    OperatorSettings wrong = station.settings();
    wrong.tx_level = 7.0;
    CHECK(!desk.apply(wrong, error) && !error.empty());
    kept = loadSettings(file.path(), error);
    CHECK(kept && *kept == station.settings());
}

ULTRA_TEST(settingsInUseButNotSavedSaySo) {
    const ScratchFile file("ultra_desk_no_folder");
    file.write("a file, where the settings' folder should be");
    SimulatedComputer computer(1);
    StationController station(operatorOf("VE2ABC"), computer.machine());
    Desk desk(station, file.path() / "station.settings");
    const auto warned = [&desk] {
        const bool said = desk.refusal().starts_with("the settings are in use but were not saved");
        desk.dismiss();
        return said;
    };
    std::string error;
    desk.setBand(Band::Narrow);
    CHECK(station.settings().band == Band::Narrow && warned());
    desk.setAnswering(session::Answering::Off);
    CHECK(warned());
    CHECK(desk.apply(station.settings(), error) && warned());
}

ULTRA_TEST(theFirstStartHasTheDefaultsAndADamagedFileSaysSo) {
    const ScratchFile file("ultra_start.settings");
    std::string error;
    CHECK(settingsAtStart(file.path(), error) == OperatorSettings{} && error.empty());
    file.write("callsign = VE2ABC\n");
    CHECK(settingsAtStart(file.path(), error).callsign == "VE2ABC" && error.empty());
    file.write("nonsense\n");
    CHECK(settingsAtStart(file.path(), error) == OperatorSettings{} && !error.empty());
    // What only the TNC reads costs the window nothing but a word.
    for (const char* line : {"host_port = abc", "ident_after_abort = maybe"}) {
        file.write(std::string("callsign = VE2ABC\n") + line + "\ntx_level = 0.25\n");
        const OperatorSettings kept = settingsAtStart(file.path(), error);
        CHECK(kept.callsign == "VE2ABC" && kept.tx_level == 0.25);
        CHECK(kept.host_port == 8300 && kept.ident_after_abort);
        CHECK(error.find("line 2: ") != std::string::npos);
    }
}

ULTRA_TEST(closingLetsTheStationEndItsCallAndClosingAgainCutsIt) {
    SimulatedStations on;
    Desk desk(on.a, {});
    desk.form.to = "W1AW";
    desk.call();
    CHECK(on.runUntil(60.0, [&on] { return on.a.snapshot().call.phase == CallPhase::Connected; }));
    desk.close();
    CHECK(desk.closing() && !desk.closed());
    CHECK(on.runUntil(300.0, [&desk] { return desk.closed(); }));

    CHECK(on.runUntilIdle(300.0));
    desk.turnOn();
    CHECK(desk.refusal().empty());
    Desk hurried(on.a, {});
    hurried.form.to = "W1AW";
    hurried.call();
    hurried.close();
    CHECK(!hurried.closed());
    hurried.close();
    CHECK(hurried.closed());
}

// A window opened for the first time, by one who only listens: nothing but the switch is needed.
ULTRA_TEST(theMonitorTakesTheStationsPlaceAndGivesItBack) {
    const ScratchFile file("first_start.settings");
    SimulatedComputer computer(1);
    StationController station(OperatorSettings{}, computer.machine());
    Desk desk(station, file.path());
    desk.toMonitor();
    CHECK(!desk.inMonitor() && desk.refusal() == "no sound card input is chosen");
    CHECK(desk.takeSoundWanted() && !desk.takeSoundWanted());
    std::string error;
    OperatorSettings settings = station.settings();
    settings.capture = "simulated";
    CHECK(desk.apply(settings, error));
    desk.toMonitor();
    CHECK(desk.inMonitor() && desk.hears() && desk.refusal().empty() && !desk.takeSoundWanted());
    const std::vector<float> audio = noiseOf(1.0, 0.01);
    std::vector<float> played(480);
    for (std::size_t at = 0; at + played.size() <= audio.size(); at += played.size()) {
        computer.period(std::span(audio).subspan(at, played.size()), played);
        desk.update();
    }
    CHECK(desk.spectrum().count() != 0 && desk.level().peakDb().has_value());
    settings.tx_level = 0.25;
    CHECK(desk.apply(settings, error) && desk.monitoring().on());
    CHECK(settingsAtStart(file.path(), error).tx_level == 0.25);

    computer.fault = "the sound card is gone";
    desk.update();
    CHECK(desk.inMonitor() && !desk.hears() && desk.monitoring().fault() == computer.fault);
    computer.fault.clear();
    desk.toMonitor();  // listens again
    CHECK(desk.hears() && desk.monitoring().fault().empty());
    desk.toStation();
    CHECK(!desk.inMonitor() && !desk.hears() && desk.refusal().empty());
    desk.toMonitor();
    desk.close();
    CHECK(desk.closed() && !desk.monitoring().on());
}

// Settings are kept before the sound devices are chosen, and turning the station on asks for them.
ULTRA_TEST(aStationWithoutSoundDevicesIsLedToThem) {
    SimulatedComputer computer(1);
    StationController station(OperatorSettings{}, computer.machine());
    Desk desk(station, {});
    desk.turnOn();
    CHECK(desk.refusal() == "no callsign is set" && !desk.takeSoundWanted());
    OperatorSettings settings = station.settings();
    settings.callsign = "VE2ABC";
    settings.capture = "simulated";
    std::string error;
    CHECK(desk.apply(settings, error));
    desk.turnOn();
    CHECK(desk.refusal() == "no sound card output is chosen" && desk.takeSoundWanted());
}

ULTRA_TEST(aStationInACallRefusesTheMonitor) {
    SimulatedStations on;
    Desk desk(on.a, {});
    desk.form.to = "W1AW";
    desk.call();
    CHECK(on.runUntil(60.0, [&on] { return on.a.snapshot().call.phase != CallPhase::Idle; }));
    desk.toMonitor();
    CHECK(!desk.inMonitor() && desk.refusal().starts_with("end the call"));
    CHECK(!desk.takeSoundWanted());
    CHECK(on.a.snapshot().power == Power::On);
}

}  // namespace ultra::app::gui

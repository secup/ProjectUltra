// A station that only listens: the switch and back, what it hears of others' calls, and its files.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

#include "app/files.hpp"
#include "app/listener.hpp"
#include "app/monitor_words.hpp"
#include "app/monitoring.hpp"
#include "app/names_file.hpp"
#include "audio/wav_file.hpp"
#include "check.hpp"
#include "engine/recording.hpp"
#include "monitor/names.hpp"
#include "scratch.hpp"
#include "simulated_stations.hpp"
#include "three_stations.hpp"

namespace ultra::app {

namespace {

// K1ABC's station is on, and its monitor looks on.
struct Three : ThreeStations {
    Monitoring monitoring{c, computers[2].machine(), scratchFolder() / "monitored" / "heard.txt"};

    Three() {
        std::string error;
        CHECK(c.start(error));
    }

    template <typename Done>
    bool runUntil(double seconds, Done done) {
        return ThreeStations::runUntil(seconds, [&] {
            monitoring.update();
            return done();
        });
    }
};

struct Folder {
    std::filesystem::path path = scratchFolder() / "monitored";
    Folder() { std::filesystem::create_directory(path); }
    ~Folder() {
        std::error_code ignored;
        std::filesystem::remove_all(path, ignored);
    }
    Folder(const Folder&) = delete;
    Folder& operator=(const Folder&) = delete;
};

bool shows(const HeardList& list, const std::string& text) {
    return std::ranges::any_of(list.lines(), [&](const HeardList::Line& line) {
        return heardText(line.heard, list.names()).find(text) != std::string::npos;
    });
}

}  // namespace

ULTRA_TEST(aListeningStationReadsTheOthersCallAndComesBack) {
    const Folder folder;
    Three air;
    std::string error;
    CHECK(air.c.setAnswering(session::Answering::Ask, error));
    air.runUntil(1.0, [] { return false; });
    const std::size_t sounds = air.meter.sounds;
    OperatorSettings saving = air.c.settings();
    saving.monitor_save = true;
    CHECK(air.c.configure(saving, error) && !air.monitoring.start(error));  // no folder
    CHECK(air.c.snapshot().power == Power::On);
    saving.monitor_folder = pathText(folder.path);
    CHECK(air.c.configure(saving, error) && air.monitoring.start(error));
    CHECK(air.c.snapshot().power == Power::Off && !air.c.start(error));

    CHECK(air.a.sendText("W1AW", "good evening", error));
    CHECK(air.a.sendFile("W1AW", "notes.bin", incompressible(300), error));
    CHECK(air.a.call("W1AW", error));
    const HeardList& heard = air.monitoring.heard();
    bool points = false;
    CHECK(air.runUntil(120.0, [&] {
        points = points || air.monitoring.constellation().latest() != nullptr;
        return !heard.calls().empty() && heard.calls().back().record.end.has_value();
    }));
    CHECK(shows(heard, "message: good evening") && shows(heard, "file notes.bin"));
    CHECK(!heard.stations().empty());
    CHECK(stationText(heard.stations().front().hash, heard.names()) == "VE2ABC");
    HeardBlock block;
    CHECK(air.monitoring.takeHeard(block) && block.sound == Sound::Received);

    const auto saved = readToSend(folder.path / "notes.bin", error);
    CHECK(saved == incompressible(300));
    CHECK(std::ranges::any_of(heard.lines(), [](const HeardList::Line& line) {
        return line.saved.find("notes.bin") != std::string::npos;
    }));
    CHECK(!shows(heard, " s, not readable"));
    CHECK(points);
    CHECK(std::isfinite(heard.stations().front().best_snr_db));
    CHECK(std::ranges::any_of(heard.stations(), [](const auto& s) { return s.rung.has_value(); }));
    CHECK(!heard.remembered(heard.stations().front().hash));
    CHECK(air.monitoring.air().channel.use != rx::ChannelUse::Unknown);

    CHECK(air.monitoring.takeSettings(error) && heard.calls().size() == 1);
    CHECK(air.monitoring.stop(error) && !air.monitoring.on());
    CHECK(air.meter.sounds == sounds);
    CHECK(!NamesFile(folder.path / "heard.txt").names().empty());
    CHECK(air.c.snapshot().power == Power::On);
    CHECK(air.c.answering() == session::Answering::Ask);
}

// What it does not use leaves it be; another bound is taken at once, and it listens on.
ULTRA_TEST(aListenerTakesChangedSettings) {
    const Folder folder;
    Three air;
    std::string error;
    OperatorSettings saving = air.c.settings();
    saving.monitor_save = true;
    saving.monitor_folder = pathText(folder.path);
    CHECK(air.c.configure(saving, error) && air.monitoring.start(error));
    saving.monitor_mb_a_day = 5.0;
    CHECK(air.c.configure(saving, error) && air.monitoring.takeSettings(error));
    CHECK(air.monitoring.on() && air.c.snapshot().power == Power::Off);
    saving.monitor_folder.clear();
    CHECK(air.c.configure(saving, error) && !air.monitoring.takeSettings(error));
    CHECK(air.monitoring.on() && error.find("no folder") != std::string::npos);
    CHECK(air.monitoring.stop(error));
}

ULTRA_TEST(aStationInACallDoesNotStandAside) {
    Three air;
    std::string error;
    Monitoring monitoring(air.a, air.computers[0].machine(), {});
    CHECK(air.a.sendText("W1AW", "good evening", error) && air.a.call("W1AW", error));
    CHECK(air.runUntil(60.0, [&] { return air.a.snapshot().call.phase != CallPhase::Idle; }));
    CHECK(!monitoring.start(error) && error.find("disconnect before") != std::string::npos);
    CHECK(!monitoring.on() && air.a.snapshot().power == Power::On);
}

ULTRA_TEST(aCardThatFailsEndsTheListeningAndTheStationStaysOff) {
    SimulatedComputer computer{1};
    StationController station{operatorOf("K1ABC"), computer.machine()};
    Monitoring monitoring{station, computer.machine(), {}};
    std::string error;
    CHECK(station.start(error) && monitoring.start(error));
    computer.fault = "the sound card is gone";
    monitoring.update();
    CHECK(!monitoring.on() && monitoring.fault() == computer.fault);
    CHECK(station.snapshot().power == Power::Off);
    computer.fault.clear();
    CHECK(station.start(error));  // the operator's to turn on again
}

ULTRA_TEST(anotherChannelIsHeardAtOnce) {
    SimulatedComputer computer{1};
    StationController station{operatorOf("K1ABC"), computer.machine()};
    Monitoring monitoring{station, computer.machine(), {}};
    std::string error;
    CHECK(monitoring.start(error) && computer.opened.input_channel == 0);
    OperatorSettings settings = station.settings();
    settings.input_channel = 2;
    CHECK(station.configure(settings, error) && monitoring.takeSettings(error));
    CHECK(monitoring.on() && computer.opened.input_channel == 2 && computer.opened.capture_only);
}

// Its operator listens on another card, which does not open: neither listens nor transmits.
ULTRA_TEST(anotherInputThatDoesNotOpenEndsTheListening) {
    SimulatedComputer computer{1};
    StationController station{operatorOf("K1ABC"), computer.machine()};
    Monitoring monitoring{station, computer.machine(), {}};
    std::string error;
    CHECK(station.start(error) && monitoring.start(error));
    OperatorSettings settings = station.settings();
    settings.capture = "missing";
    CHECK(station.configure(settings, error) && !monitoring.takeSettings(error));
    CHECK(!monitoring.on() && monitoring.fault() == "no sound card is named missing");
    CHECK(station.snapshot().power == Power::Off);
}

ULTRA_TEST(aListenerNeedsNoCallsign) {
    SimulatedComputer computer{1};
    StationController station{OperatorSettings{}, computer.machine()};
    Monitoring monitoring{station, computer.machine(), {}};
    std::string error;
    OperatorSettings settings = station.settings();
    settings.input_latency_ms = 20.0;
    settings.monitor_mb_a_day = 10.0;
    CHECK(station.configure(settings, error) && station.settings() == settings);
    CHECK(!monitoring.start(error) && error == "no audio input selected");
    settings.capture = "simulated";
    CHECK(station.configure(settings, error) && monitoring.start(error) && monitoring.on());
    CHECK(monitoring.stop(error));
    settings.callsign = "no such call";
    CHECK(!station.configure(settings, error));
    CHECK(!station.start(error) && error == "no callsign set");
    CHECK(station.snapshot().power == Power::Off);
    // A station that is on keeps the one it has.
    CHECK(station.configure(operatorOf("K1ABC"), error) && station.start(error));
    CHECK(!station.configure(OperatorSettings{}, error) && error == "no callsign set");
}

ULTRA_TEST(aStationThatWasOffStaysOffAfterTheListening) {
    SimulatedComputer computer{1};
    StationController station{operatorOf("K1ABC"), computer.machine()};
    Monitoring monitoring{station, computer.machine(), {}};
    std::string error;
    computer.refusal = "in use by another program";
    CHECK(!monitoring.start(error) && error == computer.refusal && !monitoring.on());
    computer.refusal.clear();
    CHECK(monitoring.start(error) && monitoring.stop(error));
    CHECK(station.snapshot().power == Power::Off);
}

// What the operator says of answering while the station stands aside holds when it is back.
ULTRA_TEST(answeringChangedWhileListeningHolds) {
    SimulatedComputer computer{1};
    StationController station{operatorOf("K1ABC"), computer.machine()};
    Monitoring monitoring{station, computer.machine(), {}};
    std::string error;
    for (const auto& [before, chosen] :
         {std::pair{session::Answering::Automatic, session::Answering::Off},
          std::pair{session::Answering::Off, session::Answering::Ask}}) {
        CHECK(station.setAnswering(before, error) && station.start(error));
        CHECK(monitoring.start(error) && station.setAnswering(chosen, error));
        CHECK(station.answering() == chosen && monitoring.stop(error));
        station.update();
        CHECK(station.snapshot().power != Power::Off && station.answering() == chosen);
        station.stopAtOnce();
    }
}

// A callsign heard for the first time is on the disk at once, also where the list is full.
ULTRA_TEST(aFullListStillLearnsAtOnce) {
    const Folder folder;
    const std::filesystem::path path = folder.path / "heard.txt";
    std::vector<wire::Callsign> many;
    for (std::size_t k = 0; k < monitor::Names::kMaxNames; ++k) {
        std::string name = "W" + std::to_string(k % 10);
        name += static_cast<char>('A' + k / 260);
        name += static_cast<char>('A' + k / 10 % 26);
        many.push_back(wire::makeCallsign(name).value_or(wire::Callsign{}));
    }
    std::string error;
    CHECK(NamesFile(path).save(many, error));
    Three air;
    CHECK(air.monitoring.start(error) && air.a.sendText("W1AW", "good evening", error));
    CHECK(air.a.call("W1AW", error));
    CHECK(air.runUntil(120.0, [&] {
        const auto& calls = air.monitoring.heard().calls();
        return !calls.empty() && calls.back().record.end.has_value();
    }));
    const std::vector<wire::Callsign> kept = NamesFile(path).names();
    CHECK(kept.size() == monitor::Names::kMaxNames);
    CHECK(std::ranges::find(kept, wire::makeCallsign("VE2ABC")) != kept.end());
    CHECK(air.monitoring.stop(error));
}

// The card's thread never waits for the reading: what does not fit its queue is lost, counted, and
// stands as silence, so what comes after keeps its time.
ULTRA_TEST(aListenerThatFallsBehindKeepsItsTime) {
    const ScratchFile file("ident.wav");
    std::string error;
    CHECK(engine::writeIdent(file.path(), {.band = Band::Wide, .station = "W1AW"}, error));
    const auto ident = audio::readWav(file.path(), 0, error);
    CHECK(ident.has_value());
    if (!ident) return;

    HeardQueue shown(1);
    Listener listener(engine::Threading::Threads, shown, 480, {});
    std::vector<float> played(480);
    const auto play = [&](const std::vector<float>& audio) {
        for (std::size_t at = 0; at + 480 <= audio.size(); at += 480)
            listener.period(std::span(audio).subspan(at, 480), played);
    };
    play(std::vector<float>(std::size_t{60} * 48000));  // at once: far more than it holds
    CHECK(listener.lost() != 0);
    std::vector<float> behind(48000);
    behind.insert(behind.end(), ident->samples.begin(), ident->samples.end());
    behind.resize(behind.size() + std::size_t{4} * 48000);
    // Lost blocks are made up for when the next one comes.
    while (listener.behind() != 0) {
        play(std::vector<float>(480));
        std::this_thread::sleep_for(std::chrono::milliseconds{10});
    }
    const std::uint64_t lost = listener.lost();
    const SampleTime start = listener.now() + 48000;
    for (std::size_t at = 0; at < behind.size(); at += 48000) {
        play({behind.begin() + static_cast<std::ptrdiff_t>(at),
              behind.begin() + static_cast<std::ptrdiff_t>(std::min(at + 48000, behind.size()))});
        while (listener.behind() != 0)
            std::this_thread::sleep_for(std::chrono::milliseconds{10});
    }
    CHECK(listener.lost() == lost);
    const std::vector<monitor::Heard> heard = listener.look().heard;
    CHECK(!heard.empty() && std::holds_alternative<monitor::ControlHeard>(heard.front().what));
    if (!heard.empty()) CHECK(std::abs(heard.front().at - start) <= 1);
}

}  // namespace ultra::app

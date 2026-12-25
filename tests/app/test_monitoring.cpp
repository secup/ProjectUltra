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
#include "scratch.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

namespace {

// Counts what a computer gives its card: a listener gives nothing.
class Meter final : public sim::CardClient {
   public:
    explicit Meter(SimulatedComputer& computer) : computer_(computer) {}
    bool period(std::span<const float> heard, std::span<float> played) override {
        const bool keyed = computer_.period(heard, played);
        sounds += keyed || std::ranges::any_of(played, [](float s) { return s != 0.0F; }) ? 1 : 0;
        return keyed;
    }
    std::size_t sounds = 0;

   private:
    SimulatedComputer& computer_;
};

// VE2ABC and W1AW, and K1ABC who hears both.
struct Three {
    std::array<SimulatedComputer, 3> computers{SimulatedComputer{1}, SimulatedComputer{1001},
                                               SimulatedComputer{2001}};
    StationController a{operatorOf("VE2ABC"), computers[0].machine()};
    StationController b{operatorOf("W1AW"), computers[1].machine()};
    StationController c{operatorOf("K1ABC"), computers[2].machine()};
    Monitoring monitoring{c, computers[2].machine(), scratchFolder() / "monitored" / "heard.txt"};
    Meter meter{computers[2]};
    sim::Air air = makeAir();

    Three() {
        std::string error;
        CHECK(a.start(error) && b.start(error) && c.start(error));
    }

    template <typename Done>
    bool runUntil(double seconds, Done done) {
        const SampleTime until = air.now() + samplesFromSeconds(seconds);
        while (air.now() < until) {
            air.run(samplesFromMs(50));
            a.update();
            b.update();
            c.update();
            monitoring.update();
            if (done()) return true;
        }
        return false;
    }

   private:
    sim::Air makeAir() {
        sim::StationConfig radio{};
        radio.keying = {.mode = sim::KeyingMode::Vox, .vox_attack_s = 0.03, .vox_hang_s = 0.5};
        radio.transmitter.pep_amplitude = operatorOf("VE2ABC").tx_level;
        radio.receiver.noise_sigma = 0.01;
        std::array radios{radio, radio, radio};
        radios[1].dial_error_hz = 7.3;
        radios[2].dial_error_hz = -11.0;
        std::vector<sim::PairConfig> pairs;
        for (std::size_t from = 0; from < 3; ++from)
            for (std::size_t to = 0; to < 3; ++to)
                if (from != to) pairs.push_back({.from = from, .to = to, .snr_db = 20.0});
        const std::array<sim::CardClient*, 3> clients{&computers[0], &computers[1], &meter};
        return {radios, pairs, clients, 11};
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
    CHECK(air.runUntil(120.0, [&] {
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
    CHECK(air.monitoring.air().channel.use != rx::ChannelUse::Unknown);

    CHECK(air.monitoring.stop(error) && !air.monitoring.on());
    CHECK(air.meter.sounds == sounds);
    CHECK(!NamesFile(folder.path / "heard.txt").names().empty());
    CHECK(air.c.snapshot().power == Power::On);
    CHECK(air.c.answering() == session::Answering::Ask);
}

ULTRA_TEST(aStationInACallDoesNotStandAside) {
    Three air;
    std::string error;
    Monitoring monitoring(air.a, air.computers[0].machine(), {});
    CHECK(air.a.sendText("W1AW", "good evening", error) && air.a.call("W1AW", error));
    CHECK(air.runUntil(60.0, [&] { return air.a.snapshot().call.phase != CallPhase::Idle; }));
    CHECK(!monitoring.start(error) && error.find("end the call") != std::string::npos);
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

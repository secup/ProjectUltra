// cable_station: one station on a virtual sound cable, run by lines on stdin
// (docs/design/tools.md). The window's own controller drives it. It opens a virtual cable or
// nothing: no speaker, no microphone and no radio.

#include <atomic>
#include <chrono>
#include <cstdio>
#include <exception>
#include <iostream>
#include <mutex>
#include <optional>
#include <queue>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "app/station_controller.hpp"
#include "cable_station/probed_machine.hpp"
#include "cable_station/teller.hpp"
#include "sim/noise.hpp"
#include "sweep_common/options.hpp"

namespace ultra::cable {

namespace {

struct Plan {
    app::OperatorSettings settings;
    std::optional<InputNoise> noise;
};

// A cable at rest gives digital silence, by which a station that listens first cannot judge the
// frequency: it takes it for a missing input. So there is always some noise, far under any rung's
// need, unless none is asked for.
constexpr const char* kFaintDb = "60";

std::optional<Plan> planOf(std::span<const std::string> args, std::string& error) {
    const std::optional<sweep::Options> options =
        sweep::parseOptions(args, {"me", "capture", "playback", "snr-db", "seed", "record"});
    if (!options || !options->contains("me") || !options->contains("capture") ||
        !options->contains("playback")) {
        error =
            "usage: cable_station --me CALL --capture CABLE --playback CABLE [--snr-db DB|none] "
            "[--seed N] [--record FOLDER]";
        return std::nullopt;
    }
    Plan plan;
    plan.settings.callsign = options->at("me");
    plan.settings.capture = options->at("capture");
    plan.settings.playback = options->at("playback");
    plan.settings.answering = session::Answering::Automatic;
    if (options->contains("record")) {
        plan.settings.recording = true;
        plan.settings.recording_folder = options->at("record");
    }
    const auto seed = sweep::parseOption<std::uint64_t>(*options, "seed", 1, sweep::parseCount);
    if (!seed) {
        error = "--seed is no whole number";
        return std::nullopt;
    }
    const std::string snr = options->contains("snr-db") ? options->at("snr-db") : kFaintDb;
    if (snr != "none") {
        const std::optional<double> snr_db = sweep::parseNumber(snr);
        if (!snr_db) {
            error = "--snr-db is no number, nor none";
            return std::nullopt;
        }
        // The other station plays at this one's level, and the cable changes nothing.
        plan.noise = InputNoise{.sigma = sim::noiseSigmaForSnr(*snr_db, plan.settings.tx_level),
                                .seed = *seed};
    }
    if (!namesCables({.capture = plan.settings.capture, .playback = plan.settings.playback}, error))
        return std::nullopt;
    return plan;
}

// stdin's lines, read by a thread of their own until "quit" or the end.
class Commands {
   public:
    Commands() = default;
    // Waits for the line the reader is at, or stdin's end: nothing else ends a read.
    ~Commands() {
        stopping_ = true;
        reader_.join();
    }
    Commands(const Commands&) = delete;
    Commands& operator=(const Commands&) = delete;
    std::optional<std::string> next() {
        const std::scoped_lock lock(mutex_);
        if (lines_.empty()) return std::nullopt;
        std::string line = std::move(lines_.front());
        lines_.pop();
        return line;
    }

   private:
    void read() {
        std::string line;
        do {
            if (!std::getline(std::cin, line)) line = "quit";
            const std::scoped_lock lock(mutex_);
            lines_.push(line);
        } while (line != "quit" && !stopping_);
    }

    std::mutex mutex_;
    std::queue<std::string> lines_;
    // std::thread and a flag, not jthread: Apple's libc++ has no jthread.
    std::atomic<bool> stopping_{false};
    std::thread reader_{[this] { read(); }};  // last: it uses the others
};

std::optional<std::vector<std::uint8_t>> bytesOf(const std::string& hex) {
    constexpr std::string_view kDigits = "0123456789abcdef";
    if (hex.size() % 2 != 0) return std::nullopt;
    std::vector<std::uint8_t> bytes;
    for (std::size_t i = 0; i < hex.size(); i += 2) {
        const std::size_t high = kDigits.find(hex[i]);
        const std::size_t low = kDigits.find(hex[i + 1]);
        if (high == std::string_view::npos || low == std::string_view::npos) return std::nullopt;
        bytes.push_back(static_cast<std::uint8_t>((high << 4U) | low));
    }
    return bytes;
}

bool setBand(app::StationController& station, const std::string& name, std::string& error) {
    if (name != "wide" && name != "narrow") {
        error = "no such band";
        return false;
    }
    app::OperatorSettings settings = station.settings();
    settings.band = name == "wide" ? Band::Wide : Band::Narrow;
    return station.configure(settings, error);
}

// Sends `text TO HEX` or `file TO NAME HEX`; the new entry's id is told.
bool send(app::StationController& station, const std::string& what, std::istringstream& words,
          std::string& error) {
    std::string to;
    std::string name;
    std::string hex;
    words >> to;
    if (what == "file") words >> name;
    words >> hex;
    const std::optional<std::vector<std::uint8_t>> bytes = bytesOf(hex);
    if (!bytes) {
        error = "the content is not in hexadecimal";
        return false;
    }
    if (what == "file") return station.sendFile(to, name, *bytes, error);
    return station.sendText(to, std::string(bytes->begin(), bytes->end()), error);
}

bool obey(app::StationController& station, const std::string& line, std::string& error) {
    std::istringstream words(line);
    std::string command;
    std::string argument;
    words >> command;
    if (command == "text" || command == "file") return send(station, command, words, error);
    words >> argument;
    if (command == "start") return station.start(error);
    if (command == "band") return setBand(station, argument, error);
    if (command == "call") return station.call(argument, error);
    if (command == "hangup") return station.hangUp(error);
    if (command == "memory") {
        error = "this system does not tell the memory held";
        return Teller::memory();
    }
    if (command == "stop") {
        station.stop();
        return true;
    }
    if (command == "abort") {
        station.stopAtOnce();
        return true;
    }
    error = "no such command";
    return false;
}

void run(const Plan& plan, Commands& commands) {
    CardTiming timing;
    app::StationController station(plan.settings, probedMachine(timing, plan.noise));
    Teller teller(station, timing);
    while (true) {
        station.update();
        teller.look();
        while (const std::optional<std::string> line = commands.next()) {
            if (*line == "quit") return;
            if (*line == "clock") {
                teller.clock();
                continue;
            }
            std::string error;
            if (!obey(station, *line, error)) std::cout << "refused " << error << "\n";
            teller.look();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

}  // namespace

// What went wrong is told before the reader is waited for.
bool ranWell(const Plan& plan) {
    Commands commands;
    try {
        run(plan, commands);
        return true;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "cable_station: %s\n", error.what());
        return false;
    }
}

}  // namespace ultra::cable

int main(int argc, char** argv) {
    try {
        const std::vector<std::string> args(argv + 1, argv + argc);
        std::string error;
        const std::optional<ultra::cable::Plan> plan = ultra::cable::planOf(args, error);
        if (!plan) {
            std::fprintf(stderr, "cable_station: %s\n", error.c_str());
            return 2;
        }
        return ultra::cable::ranWell(*plan) ? 0 : 1;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "cable_station: %s\n", error.what());
        return 1;
    }
}

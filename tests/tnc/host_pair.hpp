#pragma once

// Two operators' stations, each with a host program's session, hearing each other on the
// simulated air (tests/app/simulated_stations.hpp). ALPHA is VE2ABC's radio and BRAVO W1AW's.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <span>
#include <string>
#include <vector>

#include "app/monitoring.hpp"
#include "app/tnc/session.hpp"
#include "base/sample_time.hpp"
#include "simulated_stations.hpp"

namespace ultra::app::tnc {

using Bytes = std::vector<std::uint8_t>;

inline Bytes bytesOf(const std::string& text) {
    return {text.begin(), text.end()};
}

// One side's host: what it was told and sent.
class Host {
   public:
    Host(StationController& station, const std::filesystem::path& folder)
        : monitoring(station, station.machine(), {}),
          session(station, monitoring, folder,
                  [this](const std::string& note) { notes.push_back(note); }) {
        session.hostCame(0.0);
    }

    void send(const std::string& line) { session.command(bytesOf(line + "\r")); }
    void look(double now) {
        monitoring.update();
        session.update(now);
        text += session.takeReplies();
        const Bytes got = session.takeData();
        data.insert(data.end(), got.begin(), got.end());
    }
    std::ptrdiff_t told(const std::string& line) const { return std::ranges::count(all(), line); }
    std::vector<std::string> all() const {
        std::vector<std::string> lines;
        std::size_t from = 0;
        for (std::size_t end = text.find('\r'); end != std::string::npos;
             end = text.find('\r', from)) {
            lines.push_back(text.substr(from, end - from));
            from = end + 1;
        }
        return lines;
    }
    // Without what comes unasked and at no fixed place: "OK CONNECTED ALPHA BRAVO 2300 ...".
    std::string story() const {
        std::string words;
        for (const std::string& line : all()) {
            const bool telemetry = line.starts_with("PTT ") || line.starts_with("SN ") ||
                                   line.starts_with("BITRATE ") || line == "IAMALIVE" ||
                                   line.starts_with("BUFFER ");
            if (!telemetry) words += (words.empty() ? "" : " | ") + line;
        }
        return words;
    }
    void forget() { text.clear(); }

    std::vector<std::string> notes;
    std::string text;
    Bytes data;
    Monitoring monitoring;
    Session session;
};

inline OperatorSettings hostOperator(const std::string& callsign, Band band) {
    return hostSettings(operatorOf(callsign, band));
}

struct HostPair {
    SimulatedStations on;
    std::filesystem::path folder;
    Host alpha;
    Host bravo;

    explicit HostPair(Band band = Band::Wide, const std::filesystem::path& received_to = {})
        : on(band),
          folder(received_to),
          alpha(taken(on.a, hostOperator("ALPHA", band)), folder),
          bravo(taken(on.b, hostOperator("BRAVO", band)), folder) {}

    double now() const { return secondsFromSamples(on.air.now()); }

    template <typename Done>
    bool runUntil(double seconds, Done done) {
        return on.runUntil(seconds, [&] {
            alpha.look(now());
            bravo.look(now());
            return done();
        });
    }
    void run(double seconds) {
        CHECK(!runUntil(seconds, [] { return false; }));
    }
    // ALPHA calls BRAVO, who listens.
    void connect() {
        bravo.send("LISTEN ON");
        run(0.2);
        alpha.send("CONNECT ALPHA BRAVO");
        CHECK(runUntil(120.0, [this] {
            return alpha.text.find("CONNECTED ") != std::string::npos &&
                   bravo.text.find("CONNECTED ") != std::string::npos;
        }));
        alpha.forget();
        bravo.forget();
    }
    static StationController& taken(StationController& station, const OperatorSettings& settings) {
        std::string error;
        station.stopAtOnce();
        CHECK(station.configure(settings, error) && station.start(error));
        return station;
    }
};

}  // namespace ultra::app::tnc

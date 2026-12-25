#pragma once

// A station that listens before it calls, over a card that hears what the test plays to it.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "app/station_controller.hpp"
#include "check.hpp"
#include "heard_signals.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

struct ListeningStation {
    enum class Air : std::uint8_t { Quiet, Carrier, NoAudio };

    static constexpr double kCarrierHz = 1450.0;

    SimulatedComputer computer{1};
    StationController station;
    Air air = Air::Quiet;
    std::string error;

    explicit ListeningStation(const OperatorSettings& settings = operatorOf("VE2ABC"))
        : station(listening(settings), computer.machine()) {
        CHECK(station.start(error));
        CHECK(within(20.0, [this] {
            station.update();
            return station.snapshot().power == Power::On;
        }));
        CHECK(!hear(5.0, [] { return false; }));
    }

    // Until `done` holds; false when it has not within `seconds` of audio.
    template <typename Done>
    bool hear(double seconds, Done done) {
        constexpr double kLook = 0.05;
        const auto looks = static_cast<int>(std::lround(seconds / kLook));
        for (int k = 0; k < looks; ++k) {
            std::vector<float> audio = noiseOf(kLook, air == Air::NoAudio ? 0.0 : 0.01, ++looks_);
            // A whole number of cycles in 0.2 s, so that it goes on evenly from look to look.
            if (air == Air::Carrier) addTone(audio, kCarrierHz, 0.02, looks_);
            std::vector<float> played(kPeriod);
            for (std::span<const float> rest = audio; !rest.empty(); rest = rest.subspan(kPeriod))
                computer.period(rest.first(kPeriod), played);
            station.update();
            if (done()) return true;
        }
        return false;
    }

   private:
    static constexpr std::size_t kPeriod = 480;

    static OperatorSettings listening(OperatorSettings settings) {
        settings.listen_first = true;
        return settings;
    }

    static void addTone(std::vector<float>& audio, double hz, double amplitude,
                        std::uint64_t look) {
        const std::size_t before = (look % 4) * audio.size();
        std::vector<float> tone(before + audio.size());
        ultra::app::addTone(tone, hz, amplitude);
        for (std::size_t k = 0; k < audio.size(); ++k)
            audio[k] += tone[before + k];
    }

    std::uint64_t looks_ = 0;
};

}  // namespace ultra::app

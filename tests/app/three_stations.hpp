#pragma once

// VE2ABC and W1AW, and K1ABC who hears both, on one simulated air: what a monitor listens to.

#include <algorithm>
#include <array>
#include <cstddef>
#include <span>
#include <string>
#include <vector>

#include "simulated_stations.hpp"

namespace ultra::app {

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

// How K1ABC hears the other two, who hear each other at 20 dB.
struct Overheard {
    std::array<double, 2> snr_db{20.0, 20.0};
};

struct ThreeStations {
    std::array<SimulatedComputer, 3> computers{SimulatedComputer{1}, SimulatedComputer{1001},
                                               SimulatedComputer{2001}};
    StationController a{operatorOf("VE2ABC"), computers[0].machine()};
    StationController b{operatorOf("W1AW"), computers[1].machine()};
    StationController c{operatorOf("K1ABC"), computers[2].machine()};
    Meter meter{computers[2]};
    Overheard overheard;
    sim::Air air = makeAir();

    // K1ABC is off.
    explicit ThreeStations(const Overheard& heard = {}) : overheard(heard) {
        std::string error;
        CHECK(a.start(error) && b.start(error));
    }

    // Until `done` holds, which looks on for K1ABC's frontend; false when it has not within
    // `seconds` of air.
    template <typename Done>
    bool runUntil(double seconds, Done done) {
        const SampleTime until = air.now() + samplesFromSeconds(seconds);
        while (air.now() < until) {
            air.run(samplesFromMs(50));
            a.update();
            b.update();
            c.update();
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
                if (from != to)
                    pairs.push_back({.from = from,
                                     .to = to,
                                     .snr_db = to == 2 ? overheard.snr_db.at(from) : 20.0});
        const std::array<sim::CardClient*, 3> clients{&computers[0], &computers[1], &meter};
        return {radios, pairs, clients, 11};
    }
};

}  // namespace ultra::app

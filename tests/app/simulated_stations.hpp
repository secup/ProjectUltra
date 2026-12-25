#pragma once

// Two operators' stations, each a whole StationController, on sound cards the simulator runs: one
// air, in simulated time.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "app/station_controller.hpp"
#include "base/sample_time.hpp"
#include "base/splitmix64.hpp"
#include "check.hpp"
#include "sim/air.hpp"
#include "sim/card.hpp"

namespace ultra::app {

// A computer whose sound card is the simulator's. Its station runs on the card's periods.
class SimulatedComputer final : public sim::CardClient {
   public:
    explicit SimulatedComputer(std::uint64_t seed) : seed_(seed) {}

    bool period(std::span<const float> heard, std::span<float> played) override {
        if (station_ != nullptr) return station_->period(heard, played);
        std::ranges::fill(played, 0.0F);
        return false;
    }

    Machine machine() {
        return {.threading = engine::Threading::Inline,
                .open = [this](const audio::SoundCardConfig& config, audio::CardCallback& callback,
                               std::string& error) -> std::unique_ptr<Card> {
                    if (config.capture == "missing") {
                        error = "no sound card is named missing";
                        return nullptr;
                    }
                    return std::make_unique<Connector>(*this, callback);
                },
                .seed = [this] { return seed_++; }};
    }

    std::string fault;  // what the card says is wrong with it

   private:
    class Connector final : public Card {
       public:
        Connector(SimulatedComputer& computer, audio::CardCallback& station)
            : computer_(computer), opened_for_(station) {}
        bool start(std::string& /*error*/) override {
            computer_.station_ = &opened_for_;
            return true;
        }
        void stop() override { computer_.station_ = nullptr; }
        std::string fault() override { return computer_.fault; }
        std::string captureName() const override { return "simulated input"; }
        std::string playbackName() const override { return "simulated output"; }

       private:
        SimulatedComputer& computer_;
        audio::CardCallback& opened_for_;
    };

    audio::CardCallback* station_ = nullptr;
    std::uint64_t seed_;
};

inline OperatorSettings operatorOf(const std::string& callsign, Band band = Band::Wide) {
    OperatorSettings settings;
    settings.band = band;
    settings.callsign = callsign;
    settings.take_calls = true;
    settings.input_latency_ms = 20.0;  // the simulated card's two periods
    settings.output_latency_ms = 0.0;
    return settings;
}

// Bytes compression cannot shorten.
inline std::vector<std::uint8_t> incompressible(std::size_t bytes) {
    std::vector<std::uint8_t> file(bytes);
    std::uint64_t state = 1;
    for (std::uint8_t& byte : file)
        byte = static_cast<std::uint8_t>(splitmix64Next(state) >> 56);
    return file;
}

// How two stations hear each other.
struct Between {
    double snr_db = 20.0;
    std::optional<sim::FadingProfile> fading = std::nullopt;
    double dial_hz = 7.3;  // how far VE2ABC's dial is above W1AW's: two radios never agree
};

// VE2ABC and W1AW hearing each other, both on.
struct SimulatedStations {
    Band band = Band::Wide;
    Between between;
    SimulatedComputer a_computer{1};
    SimulatedComputer b_computer{1001};
    StationController a{operatorOf("VE2ABC", band), a_computer.machine()};
    StationController b{operatorOf("W1AW", band), b_computer.machine()};
    sim::Air air = makeAir();

    explicit SimulatedStations(Band on_band = Band::Wide, const Between& heard = {})
        : band(on_band), between(heard) {
        std::string error;
        CHECK(a.start(error) && b.start(error));
    }

    // Until `done` holds; false when it has not within `seconds` of air.
    template <typename Done>
    bool runUntil(double seconds, Done done) {
        constexpr SampleTime kLook = samplesFromMs(50);
        const SampleTime until = air.now() + samplesFromSeconds(seconds);
        while (air.now() < until) {
            air.run(kLook);
            a.update();
            b.update();
            if (done()) return true;
        }
        return false;
    }

    bool runUntilIdle(double seconds) {
        return runUntil(seconds, [this] {
            return a.snapshot().call.phase == CallPhase::Idle &&
                   b.snapshot().call.phase == CallPhase::Idle;
        });
    }

   private:
    sim::Air makeAir() {
        sim::StationConfig radio{};
        radio.keying = {.mode = sim::KeyingMode::Vox, .vox_attack_s = 0.03, .vox_hang_s = 0.5};
        radio.transmitter.pep_amplitude = operatorOf("VE2ABC").tx_level;
        radio.receiver.noise_sigma = 0.01;
        std::array radios{radio, radio};
        radios[0].dial_error_hz = between.dial_hz;
        const auto pair = [this](std::size_t from, std::size_t to) {
            return sim::PairConfig{
                .from = from, .to = to, .snr_db = between.snr_db, .fading = between.fading};
        };
        const std::array pairs{pair(0, 1), pair(1, 0)};
        const std::array<sim::CardClient*, 2> clients{&a_computer, &b_computer};
        return {radios, pairs, clients, 7};
    }
};

}  // namespace ultra::app

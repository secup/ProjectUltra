#pragma once

// Two operators' stations, each a whole StationController, on sound cards the simulator runs: one
// air, in simulated time.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <thread>
#include <vector>

#include "app/files.hpp"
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
        ++periods_;
        if (station_ != nullptr) return follow(station_->period(heard, played));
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
                    opened = config;
                    return std::make_unique<Connector>(*this, callback);
                },
                .seed = [this] { return seed_++; },
                .utc = [this] { return utc(); },
                // Room for a slow computer: what the test of the keying says is then the radio's.
                .longest_radio_test = samplesFromMs(10'000)};
    }

    // Simulated: an evening that begins with the card's first period.
    std::chrono::system_clock::time_point utc() const {
        using namespace std::chrono;
        return sys_days{days{20000}} + hours{20} + milliseconds{10 * periods_.load()};
    }

    std::string fault;              // what the card says is wrong with it
    std::string refusal;            // why it does not start
    int refusals = 0;               // how often it refuses before it starts again
    audio::SoundCardConfig opened;  // what the card was last opened with

   private:
    class Connector final : public Card {
       public:
        Connector(SimulatedComputer& computer, audio::CardCallback& station)
            : computer_(computer), opened_for_(station) {}
        bool start(std::string& error) override {
            error = computer_.refusal;
            if (error.empty() && computer_.refusals > 0) {
                --computer_.refusals;
                error = "the card is busy";
            }
            if (!error.empty()) return false;
            computer_.station_ = &opened_for_;
            return true;
        }
        void stop() override { computer_.station_ = nullptr; }
        std::uint64_t pttEdges() const override { return computer_.edges_; }
        std::uint64_t periods() const override { return computer_.periods_; }
        // Simulated time stands still between two looks, however long they take.
        SampleTime stallBound() const override { return samplesFromSeconds(600.0); }
        std::string fault() override { return computer_.fault; }
        std::string captureName() const override { return "simulated input"; }
        std::string playbackName() const override { return "simulated output"; }

       private:
        SimulatedComputer& computer_;
        audio::CardCallback& opened_for_;
    };

    bool follow(bool ptt) {
        if (ptt != (edges_ % 2 == 1)) ++edges_;
        return ptt;
    }

    audio::CardCallback* station_ = nullptr;
    std::atomic<std::uint64_t> edges_{0};
    std::atomic<std::uint64_t> periods_{0};
    std::uint64_t seed_;
};

inline OperatorSettings operatorOf(const std::string& callsign, Band band = Band::Wide) {
    OperatorSettings settings;
    settings.band = band;
    settings.callsign = callsign;
    settings.capture = settings.playback = "simulated";
    settings.answering = session::Answering::Automatic;
    settings.listen_first = false;     // the simulated air is digital silence, which is no audio
    settings.input_latency_ms = 20.0;  // the simulated card's two periods
    settings.output_latency_ms = 0.0;
    return settings;
}

inline OperatorSettings recordingTo(const std::filesystem::path& folder) {
    OperatorSettings settings = operatorOf("VE2ABC");
    settings.recording = true;
    settings.recording_folder = pathText(folder);
    return settings;
}

// A second of the station's card, its recorder's thread given time to write.
inline void aSecond(SimulatedComputer& computer, StationController& station) {
    const std::vector<float> quiet(480, 0.0F);
    std::vector<float> played(480);
    for (int k = 0; k < 100; ++k) {
        computer.period(quiet, played);
        station.update();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

// Bytes compression cannot shorten.
inline std::vector<std::uint8_t> incompressible(std::size_t bytes) {
    std::vector<std::uint8_t> file(bytes);
    std::uint64_t state = 1;
    for (std::uint8_t& byte : file)
        byte = static_cast<std::uint8_t>(splitmix64Next(state) >> 56);
    return file;
}

// A radio's line keeps real time, whatever the simulated card does.
template <typename Done>
bool within(double seconds, Done done) {
    const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (!done()) {
        if (std::chrono::steady_clock::now() > until) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return true;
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

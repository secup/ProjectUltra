#include "frame_probe/simulate.hpp"

#include <algorithm>
#include <array>
#include <span>

#include "sim/card.hpp"

namespace ultra::probe {

namespace {

// Plays the transmission once, PTT keyed while any of it remains.
class Player : public sim::CardClient {
   public:
    explicit Player(const std::vector<float>& audio) : audio_(audio) {}
    bool period(std::span<const float> /*heard*/, std::span<float> played) override {
        const std::size_t take = std::min(played.size(), audio_.size() - next_);
        std::copy_n(audio_.begin() + static_cast<std::ptrdiff_t>(next_), take, played.begin());
        std::fill(played.begin() + static_cast<std::ptrdiff_t>(take), played.end(), 0.0F);
        next_ += take;
        return take > 0;
    }

   private:
    const std::vector<float>& audio_;
    std::size_t next_ = 0;
};

// Records everything its card hears.
class Recorder : public sim::CardClient {
   public:
    bool period(std::span<const float> heard, std::span<float> played) override {
        recorded.insert(recorded.end(), heard.begin(), heard.end());
        std::fill(played.begin(), played.end(), 0.0F);
        return false;
    }
    std::vector<float> recorded;
};

}  // namespace

SimCapture simulateCapture(const std::vector<float>& played, const SimChannel& channel) {
    std::array<sim::StationConfig, 2> stations{};
    stations[0].transmitter.pep_amplitude = channel.peak;
    stations[0].transmitter.drive_db = channel.drive_db;
    stations[0].dial_error_hz = channel.dial_hz;
    stations[1].card.clock_ppm = channel.clock_ppm;
    // The recorder's noise floor: any level does, the pair's SNR sets the signal against it.
    stations[1].receiver.noise_sigma = 0.01;
    const std::array<sim::PairConfig, 1> pairs{
        {{.from = 0, .to = 1, .snr_db = channel.snr_db, .fading = channel.fading}}};
    Player player(played);
    Recorder recorder;
    const std::array<sim::CardClient*, 2> clients{&player, &recorder};
    sim::Air air(stations, pairs, clients, channel.seed);
    air.run(static_cast<SampleTime>(played.size()));
    return {.recorded = std::move(recorder.recorded), .truth = air.truth(0, 1)};
}

}  // namespace ultra::probe

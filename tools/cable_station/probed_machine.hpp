#pragma once

// This computer as the station sees it, with a probe between the sound card and the station: how
// evenly the card calls, and noise at its input where asked.

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "app/card.hpp"
#include "audio/sound_card.hpp"
#include "sim/random.hpp"

namespace ultra::cable {

// One opening of the card, from its first period on. Written by the card's thread, read by any.
struct CardTiming {
    std::atomic<std::uint64_t> samples{0};  // heard before the newest period
    // At the newest period's start, the computer's clock since the first one's less the samples
    // heard between the two.
    std::atomic<double> behind_ms{0.0};
    std::atomic<double> longest_gap_ms{0.0};      // between the starts of two periods
    std::atomic<double> longest_station_ms{0.0};  // the station's own work in one
    std::atomic<double> loudest{0.0};             // the input's largest sample, before the noise
};

// The noise's standard deviation; the draws' seed.
struct InputNoise {
    double sigma = 0.0;
    std::uint64_t seed = 1;
};

class Probe final : public audio::CardCallback {
   public:
    Probe(audio::CardCallback& station, CardTiming& timing, const std::optional<InputNoise>& noise,
          std::size_t period_samples);
    bool period(std::span<const float> heard, std::span<float> played) override;

   private:
    using Clock = std::chrono::steady_clock;

    audio::CardCallback& station_;
    CardTiming& timing_;
    double sigma_ = 0.0;
    std::optional<sim::Random> random_;  // with noise only
    std::vector<float> noisy_;           // one period, sized before the card starts
    std::uint64_t samples_ = 0;          // heard so far
    std::optional<Clock::time_point> first_;
    Clock::time_point last_;
};

// Whether both of `config`'s devices are virtual cables, by name; else `error`. The card opens by
// whole names (audio::cardDeviceNamed), so nothing else: a cable reaches no loudspeaker, no
// microphone and no radio.
bool namesCables(const audio::SoundCardConfig& config, std::string& error);

// app::thisMachine() with a Probe in every card it opens; each opening starts `timing` afresh. It
// opens nothing that namesCables refuses at that moment.
app::Machine probedMachine(CardTiming& timing, std::optional<InputNoise> noise);

}  // namespace ultra::cable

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
#include <vector>

#include "app/card.hpp"
#include "audio/sound_card.hpp"
#include "sim/random.hpp"

namespace ultra::cable {

// One opening of the card, from its first period on. Written by the card's thread, read by any.
struct CardTiming {
    std::atomic<std::uint64_t> samples{0};        // heard before the newest period
    std::atomic<double> longest_gap_ms{0.0};      // between the starts of two periods
    std::atomic<double> longest_station_ms{0.0};  // the station's own work in one
    std::atomic<double> elapsed_s{0.0};           // the first period's start to the newest's
    std::atomic<double> loudest{0.0};             // the input's largest sample, before the noise
};

// The noise's standard deviation; the draws' seed.
struct InputNoise {
    double sigma = 0.0;
    std::uint64_t seed = 1;
};

class Probe final : public audio::CardCallback {
   public:
    Probe(audio::CardCallback& station, CardTiming& timing, const std::optional<InputNoise>& noise);
    bool period(std::span<const float> heard, std::span<float> played) override;

   private:
    using Clock = std::chrono::steady_clock;

    audio::CardCallback& station_;
    CardTiming& timing_;
    double sigma_ = 0.0;
    std::optional<sim::Random> random_;  // with noise only
    std::vector<float> noisy_;
    std::optional<Clock::time_point> first_;
    Clock::time_point last_;
};

// app::thisMachine() with a Probe in every card it opens; each opening starts `timing` afresh.
app::Machine probedMachine(CardTiming& timing, std::optional<InputNoise> noise);

}  // namespace ultra::cable

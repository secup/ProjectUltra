#pragma once

// Audio a station may hear, made to order: noise, a carrier, a sweep.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <vector>

#include "app/heard_audio.hpp"
#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "sim/random.hpp"

namespace ultra::app {

inline std::vector<float> noiseOf(double seconds, double sigma, std::uint64_t seed = 1) {
    sim::Random random(seed);
    std::vector<float> audio(static_cast<std::size_t>(samplesFromSeconds(seconds)));
    for (float& sample : audio)
        sample = static_cast<float>(sigma * random.gaussian());
    return audio;
}

// Adds a carrier that goes evenly from `from_hz` to `to_hz` over the audio.
inline void addSweep(std::span<float> audio, double from_hz, double to_hz, double amplitude) {
    const double length = static_cast<double>(audio.size());
    for (std::size_t n = 0; n < audio.size(); ++n) {
        const double t = static_cast<double>(n);
        const double cycles =
            (from_hz * t + (to_hz - from_hz) * t * t / (2.0 * length)) / kSampleRateHz;
        audio[n] += static_cast<float>(amplitude * std::sin(2.0 * std::numbers::pi * cycles));
    }
}

inline void addTone(std::span<float> audio, double hz, double amplitude) {
    addSweep(audio, hz, hz, amplitude);
}

// Gives `taker` the audio as the card's thread would; `after`: what it comes after.
template <typename Taker>
void hear(Taker& taker, std::span<const float> audio, Sound sound = Sound::Received,
          After after = After::TheLastBlock) {
    while (!audio.empty()) {
        HeardBlock block{.sound = sound, .after = after};
        block.count = std::min(audio.size(), block.samples.size());
        std::ranges::copy(audio.first(block.count), block.samples.begin());
        audio = audio.subspan(block.count);
        after = After::TheLastBlock;
        taker.take(block);
    }
}

}  // namespace ultra::app

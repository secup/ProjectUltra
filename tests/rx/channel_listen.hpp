#pragma once

// A band to listen to, noise and what a receiver does to it, and what rx::ChannelSense made of it.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/band.hpp"
#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "channel_signals.hpp"
#include "check.hpp"
#include "dsp/fir.hpp"
#include "rx/channel_sense.hpp"
#include "sim/if_filter.hpp"
#include "sim/random.hpp"

namespace ultra::rx::channel_test {

inline constexpr std::size_t kPiece = 1024;

inline std::vector<float> noise(double seconds, std::uint64_t seed) {
    sim::Random random(seed);
    std::vector<float> audio(samplesOf(seconds));
    for (float& x : audio)
        x = static_cast<float>(test::kNoiseSigma * random.gaussian());
    return audio;
}

// Adds a signal at kPeak, `snr_db` over the noise.
inline void add(std::vector<float>& audio, std::span<const float> signal, double at_s,
                double snr_db) {
    const double gain = sim::pathGainForSnr(snr_db, test::kPeak, test::kNoiseSigma);
    const std::size_t from = samplesOf(at_s);
    for (std::size_t n = 0; n < signal.size() && from + n < audio.size(); ++n)
        audio[from + n] += static_cast<float>(gain) * signal[n];
}

struct Heard {
    int busy_runs = 0;       // times Busy began
    double busy_s = 0.0;     // in all
    double last_busy = 0.0;  // when it was last Busy, in seconds
    SampleTime longest_clear = 0;
};

inline Heard listen(ChannelSense& sense, std::span<const float> audio) {
    Heard heard;
    bool was = sense.reading().use == ChannelUse::Busy;
    for (std::size_t at = 0; at + kPiece <= audio.size(); at += kPiece) {
        sense.push(audio.subspan(at, kPiece), true);
        const ChannelReading& reading = sense.reading();
        const bool busy = reading.use == ChannelUse::Busy;
        heard.busy_runs += busy && !was ? 1 : 0;
        if (busy) {
            heard.busy_s += static_cast<double>(kPiece) / kSampleRateHz;
            heard.last_busy = static_cast<double>(at + kPiece) / kSampleRateHz;
        } else if (reading.use == ChannelUse::Clear) {
            heard.longest_clear = std::max(heard.longest_clear, reading.clear_for);
        }
        was = busy;
    }
    return heard;
}

inline sim::IfFilterConfig ifFilterOf(Band band, double tilt_db = 0.0) {
    sim::IfFilterConfig config{.low_hz = 300.0, .high_hz = 2700.0};
    if (band != Band::Wide) config = {.low_hz = 1250.0, .high_hz = 1750.0};
    config.tilt_db = tilt_db;
    return config;
}

inline std::vector<float> throughIf(const std::vector<float>& audio,
                                    const sim::IfFilterConfig& config) {
    const auto design = sim::IfFilter::design(config);
    CHECK(design.has_value());
    if (!design) return audio;
    dsp::FftFir fir(design->taps());
    std::vector<float> out(audio.size());
    for (std::size_t n = 0; n < audio.size(); ++n)
        out[n] = fir.step(audio[n]).real();
    return out;
}

// The set's IF filter, and after it an AGC that holds the noise's own peaks at its ceiling.
inline std::vector<float> throughAgc(const std::vector<float>& audio, Band band, double release_s) {
    const auto config = ifFilterOf(band);
    auto out = throughIf(audio, config);
    const double share = (config.high_hz - config.low_hz) / (kSampleRateHz / 2.0);
    applyAgc(out, 3.0 * test::kNoiseSigma * std::sqrt(share), release_s);
    return out;
}

// Static: crashes of 5 to 150 ms, one in a second and a half on average, 10 to 30 dB over the
// noise, and as many single clicks.
inline void addCrashes(std::vector<float>& audio, std::uint64_t seed) {
    sim::Random random(seed);
    double at = 0.0;
    while ((at += 3.0 * random.uniform()) * kSampleRateHz < static_cast<double>(audio.size())) {
        const auto from = samplesOf(at);
        const auto length = samplesOf(0.005 + 0.145 * random.uniform());
        const double level =
            test::kNoiseSigma * amplitudeRatioFromDb(10.0 + 20.0 * random.uniform());
        for (std::size_t n = 0; n < length && from + n < audio.size(); ++n)
            audio[from + n] += static_cast<float>(
                level * random.gaussian() *
                std::exp(-3.0 * static_cast<double>(n) / static_cast<double>(length)));
        const auto click = samplesOf(at + random.uniform());
        if (click < audio.size()) audio[click] += 0.5F;
    }
}

}  // namespace ultra::rx::channel_test

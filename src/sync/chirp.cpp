#include "sync/chirp.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <numbers>

#include "base/units.hpp"

namespace ultra::sync {

namespace {

// Raised-cosine ramps of `ramp` samples at both ends of `length`.
double envelope(std::size_t n, std::size_t length, std::size_t ramp) {
    const std::size_t from_edge = std::min(n, length - 1 - n);
    if (from_edge >= ramp) return 1.0;
    return 0.5 - 0.5 * std::cos(std::numbers::pi * (static_cast<double>(from_edge) + 0.5) /
                                static_cast<double>(ramp));
}

}  // namespace

SampleTime sweepSamples(const ChirpGeometry& geometry) {
    return samplesFromSeconds(geometry.sweep_s);
}

SampleTime sweepSpacingSamples(const ChirpGeometry& geometry) {
    return sweepSamples(geometry) + samplesFromSeconds(geometry.gap_s);
}

std::vector<dsp::Complex> chirpSweep(const ChirpGeometry& geometry, bool up) {
    const auto length = static_cast<std::size_t>(sweepSamples(geometry));
    const auto ramp = static_cast<std::size_t>(samplesFromSeconds(geometry.ramp_s));
    const double rate = geometry.sweepRateHzPerS() * (up ? 1.0 : -1.0);
    const double start_hz = up ? geometry.low_hz : geometry.high_hz;
    std::vector<dsp::Complex> samples(length);
    for (std::size_t n = 0; n < length; ++n) {
        const double t = static_cast<double>(n) / kSampleRateHz;
        const double phase = 2.0 * std::numbers::pi * (start_hz * t + 0.5 * rate * t * t);
        samples[n] = std::polar(static_cast<float>(envelope(n, length, ramp)),
                                static_cast<float>(std::remainder(phase, 2.0 * std::numbers::pi)));
    }
    return samples;
}

std::vector<float> dualChirp(const ChirpGeometry& geometry, double amplitude, ChirpOrder order) {
    const auto gap = static_cast<std::size_t>(samplesFromSeconds(geometry.gap_s));
    const bool up_first = order == ChirpOrder::UpDown;
    std::vector<float> audio;
    for (const bool up : {up_first, !up_first}) {
        for (const dsp::Complex& sample : chirpSweep(geometry, up))
            audio.push_back(static_cast<float>(amplitude * static_cast<double>(sample.real())));
        audio.insert(audio.end(), gap, 0.0f);
    }
    return audio;
}

}  // namespace ultra::sync

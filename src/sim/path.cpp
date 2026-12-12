#include "sim/path.hpp"

#include <cassert>
#include <cmath>
#include <numbers>

#include "base/units.hpp"

namespace ultra::sim {

namespace {

// Everything a modem sends sits above 100 Hz, where an SSB radio's audio passband starts. Images
// 60 dB down sit 20 dB under the noise at the highest SNR the truth tests use (40 dB).
constexpr dsp::AnalyticDesign kPathAnalytic{.transition_hz = 100.0, .stopband_db = 60.0};

}  // namespace

Path::Path(const PathConfig& config, const Random& random)
    : config_(config), analytic_(kPathAnalytic, kSampleRateHz) {
    if (!config_.fading) return;
    taps_.emplace_back(config_.fading->spread_hz, random.child("fading:path1"));
    taps_.emplace_back(config_.fading->spread_hz, random.child("fading:path2"));
    const auto delay =
        static_cast<std::size_t>(std::llround(config_.fading->delay_s * kSampleRateHz));
    assert(delay > 0);
    delayed_.assign(delay, 0.0);
}

float Path::step(float input) {
    const std::complex<double> analytic(analytic_.step(input));
    std::complex<double> out = analytic;
    if (!taps_.empty()) {
        const std::complex<double> delayed = delayed_[delayed_head_];
        delayed_[delayed_head_] = analytic;
        delayed_head_ = (delayed_head_ + 1) % delayed_.size();
        out = (taps_[0].step() * analytic + taps_[1].step() * delayed) / std::numbers::sqrt2;
    }
    out *= config_.gain * std::polar(1.0, offset_phase_);
    offset_phase_ = std::remainder(
        offset_phase_ + 2.0 * std::numbers::pi * config_.dial_offset_hz / kSampleRateHz,
        2.0 * std::numbers::pi);
    return static_cast<float>(out.real());
}

void Path::process(std::span<const float> input, std::span<float> output) {
    assert(output.size() == input.size());
    for (std::size_t i = 0; i < input.size(); ++i)
        output[i] = step(input[i]);
}

std::complex<double> Path::frequencyResponse(double frequency_hz) const {
    if (taps_.empty()) return config_.gain;
    const double delay_samples = static_cast<double>(delayed_.size());
    const std::complex<double> second_path =
        std::polar(1.0, -2.0 * std::numbers::pi * frequency_hz * delay_samples / kSampleRateHz);
    return config_.gain * (taps_[0].current() + taps_[1].current() * second_path) /
           std::numbers::sqrt2;
}

}  // namespace ultra::sim

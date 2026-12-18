#include "sim/path.hpp"

#include <cassert>
#include <cmath>
#include <numbers>

#include "base/units.hpp"

namespace ultra::sim {

Path::Path(const PathConfig& config, const Random& random)
    : config_(config), offset_hz_(config.dial_offset_hz) {
    updateProfiles();
    if (!config_.fading) return;
    taps_.emplace_back(config_.fading->spread_hz, random.child("fading:path1"));
    taps_.emplace_back(config_.fading->spread_hz, random.child("fading:path2"));
    const auto delay =
        static_cast<std::size_t>(std::llround(config_.fading->delay_s * kSampleRateHz));
    assert(delay > 0);
    delayed_.assign(delay, 0.0);
}

void Path::updateProfiles() {
    const double t_s = static_cast<double>(sample_) / kSampleRateHz;
    if (!config_.dial_change.constant())
        offset_hz_ = config_.dial_offset_hz + config_.dial_change.hzAt(t_s);
    if (config_.level.constant()) return;
    level_db_ = config_.level.dbAt(t_s);
    level_gain_ = amplitudeRatioFromDb(level_db_);
}

float Path::step(std::complex<double> analytic) {
    if (sample_ % kLevelStepSamples == 0) updateProfiles();
    ++sample_;
    std::complex<double> out = analytic;
    if (!taps_.empty()) {
        const std::complex<double> delayed = delayed_[delayed_head_];
        delayed_[delayed_head_] = analytic;
        delayed_head_ = (delayed_head_ + 1) % delayed_.size();
        out = (taps_[0].step() * analytic + taps_[1].step() * delayed) / std::numbers::sqrt2;
    }
    out *= config_.gain * level_gain_ * std::polar(1.0, offset_phase_);
    offset_phase_ =
        std::remainder(offset_phase_ + 2.0 * std::numbers::pi * offset_hz_ / kSampleRateHz,
                       2.0 * std::numbers::pi);
    return static_cast<float>(out.real());
}

void Path::process(std::span<const std::complex<double>> analytic, std::span<float> output) {
    assert(output.size() == analytic.size());
    for (std::size_t i = 0; i < analytic.size(); ++i)
        output[i] = step(analytic[i]);
}

std::complex<double> Path::frequencyResponse(double frequency_hz) const {
    if (taps_.empty()) return config_.gain * level_gain_;
    const double delay_samples = static_cast<double>(delayed_.size());
    const std::complex<double> second_path =
        std::polar(1.0, -2.0 * std::numbers::pi * frequency_hz * delay_samples / kSampleRateHz);
    return config_.gain * level_gain_ * (taps_[0].current() + taps_[1].current() * second_path) /
           std::numbers::sqrt2;
}

}  // namespace ultra::sim

#include "app/input_level.hpp"

#include <algorithm>
#include <cmath>

#include "base/units.hpp"

namespace ultra::app {

namespace {

// The largest positive sample of a 16-bit converter, the coarsest a radio's card has.
constexpr float kFullScale = 32767.0F / 32768.0F;
constexpr double kFallDbPerSecond = 20.0;

float loudestOf(const HeardBlock& block) {
    float loudest = 0.0F;
    for (const float sample : block.audio())
        loudest = std::max(loudest, std::abs(sample));
    return loudest;
}

// The block's loudest sample, or `peak` fallen by its length.
double peakAfter(double peak, const HeardBlock& block) {
    const double fall = kFallDbPerSecond * secondsFromSamples(static_cast<SampleTime>(block.count));
    return std::max(static_cast<double>(loudestOf(block)), peak * std::pow(10.0, -fall / 20.0));
}

std::optional<double> dbOf(double peak) {
    if (peak <= 0.0) return std::nullopt;
    return dbFromAmplitudeRatio(peak);
}

}  // namespace

void InputLevel::take(const HeardBlock& block) {
    if (block.after == After::NewInput) *this = {};
    if (block.sound == Sound::Sent) sent_peak_ = peakAfter(sent_peak_, block);
    if (block.sound != Sound::Received) return;
    const auto length = static_cast<SampleTime>(block.count);
    const float loudest = loudestOf(block);
    peak_ = peakAfter(peak_, block);
    clipping_left_ = loudest >= kFullScale ? samplesFromMs(2000)
                                           : std::max<SampleTime>(clipping_left_ - length, 0);
    zeros_ = loudest > 0.0F ? 0 : zeros_ + length;
}

std::optional<double> InputLevel::peakDb() const {
    return dbOf(peak_);
}

std::optional<double> InputLevel::sentPeakDb() const {
    return dbOf(sent_peak_);
}

}  // namespace ultra::app

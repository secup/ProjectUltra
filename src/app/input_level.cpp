#include "app/input_level.hpp"

#include <algorithm>
#include <cmath>

#include "base/units.hpp"

namespace ultra::app {

namespace {

// The largest positive sample of a 16-bit converter, the coarsest a radio's card has.
constexpr float kFullScale = 32767.0F / 32768.0F;
constexpr double kFallDbPerSecond = 20.0;

}  // namespace

void InputLevel::take(const HeardBlock& block) {
    if (block.after == After::NewInput) *this = {};
    if (block.deaf) return;
    const auto length = static_cast<SampleTime>(block.count);
    float loudest = 0.0F;
    for (const float sample : block.audio())
        loudest = std::max(loudest, std::abs(sample));
    const double fall = kFallDbPerSecond * secondsFromSamples(length);
    peak_ = std::max(static_cast<double>(loudest), peak_ * std::pow(10.0, -fall / 20.0));
    clipping_left_ = loudest >= kFullScale ? samplesFromMs(2000)
                                           : std::max<SampleTime>(clipping_left_ - length, 0);
    zeros_ = loudest > 0.0F ? 0 : zeros_ + length;
}

std::optional<double> InputLevel::peakDb() const {
    if (peak_ <= 0.0) return std::nullopt;
    return dbFromAmplitudeRatio(peak_);
}

}  // namespace ultra::app

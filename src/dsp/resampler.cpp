#include "dsp/resampler.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <complex>
#include <numbers>

#include "base/units.hpp"

namespace ultra::dsp {

namespace {

// Grids fine enough that the response cannot peak between their points: the kernel spans a few
// samples, so its response varies on the scale of fs / (2 * half_width) in f and of 1 in mu.
constexpr int kPositionGrid = 32;
constexpr int kFrequencyGrid = 64;

double sinc(double t) {
    if (t == 0.0) return 1.0;
    const double x = std::numbers::pi * t;
    return std::sin(x) / x;
}

double windowedSinc(double t, std::size_t half_width, const KaiserWindow& window) {
    return sinc(t) * window(t / static_cast<double>(half_width));
}

}  // namespace

double resamplerWorstError(std::size_t half_width, const ResamplerDesign& design,
                           double sample_rate_hz) {
    const KaiserWindow window(kaiserBeta(design.error_db));
    const auto width = static_cast<int>(half_width);
    double worst = 0.0;
    for (int p = 0; p < kPositionGrid; ++p) {
        const double mu = static_cast<double>(p) / kPositionGrid;
        for (int q = 0; q <= kFrequencyGrid; ++q) {
            const double omega =
                2.0 * std::numbers::pi * design.passband_hz * q / (kFrequencyGrid * sample_rate_hz);
            std::complex<double> response = 0.0;
            for (int j = 1 - width; j <= width; ++j) {
                const double t = mu - j;
                response += windowedSinc(t, half_width, window) * std::polar(1.0, -omega * t);
            }
            worst = std::max(worst, std::abs(response - 1.0));
        }
    }
    return worst;
}

std::size_t resamplerHalfWidth(const ResamplerDesign& design, double sample_rate_hz) {
    assert(design.passband_hz > 0.0 && design.passband_hz < sample_rate_hz / 2.0);
    // The sinc's transition is centred on Nyquist and reaches down to the passband edge.
    const double transition = (sample_rate_hz - 2.0 * design.passband_hz) / sample_rate_hz;
    const double estimate = kaiserLengthEstimate(design.error_db, transition);
    auto half_width = static_cast<std::size_t>(std::ceil(estimate / 2.0));
    const std::size_t limit = 2 * half_width + 2;
    const double error_limit = amplitudeRatioFromDb(-design.error_db);
    while (resamplerWorstError(half_width, design, sample_rate_hz) > error_limit) {
        assert(half_width < limit && "the design cannot keep its promise");
        if (half_width >= limit) break;
        ++half_width;
    }
    return half_width;
}

Resampler::Resampler(const ResamplerDesign& design, double sample_rate_hz, double step)
    : step_(step),
      half_width_(resamplerHalfWidth(design, sample_rate_hz)),
      window_(kaiserBeta(design.error_db)),
      history_(half_width_ - 1, 0.0f),
      base_(1 - static_cast<std::int64_t>(half_width_)) {
    assert(std::abs(step - 1.0) <= kMaxStepOffset);
}

double Resampler::kernel(double t) const {
    return windowedSinc(t, half_width_, window_);
}

float Resampler::interpolate(double position) const {
    const double whole = std::floor(position);
    const double mu = position - whole;
    const auto centre = static_cast<std::int64_t>(whole);
    const auto width = static_cast<std::int64_t>(half_width_);
    double sum = 0.0;
    for (std::int64_t j = 1 - width; j <= width; ++j) {
        const auto index = static_cast<std::size_t>(centre + j - base_);
        sum += static_cast<double>(history_[index]) * kernel(mu - static_cast<double>(j));
    }
    return static_cast<float>(sum);
}

void Resampler::process(std::span<const float> input, std::vector<float>& output) {
    history_.insert(history_.end(), input.begin(), input.end());
    const std::int64_t received_end = base_ + static_cast<std::int64_t>(history_.size());
    const auto width = static_cast<std::int64_t>(half_width_);
    for (;;) {
        const double position = static_cast<double>(next_output_) * step_;
        if (static_cast<std::int64_t>(std::floor(position)) + width >= received_end) break;
        output.push_back(interpolate(position));
        ++next_output_;
    }
    // Keep only what the next output reads.
    const double next_position = static_cast<double>(next_output_) * step_;
    const std::int64_t first_needed =
        static_cast<std::int64_t>(std::floor(next_position)) + 1 - width;
    const std::int64_t drop = std::clamp<std::int64_t>(first_needed - base_, 0,
                                                       static_cast<std::int64_t>(history_.size()));
    history_.erase(history_.begin(), history_.begin() + drop);
    base_ += drop;
}

}  // namespace ultra::dsp

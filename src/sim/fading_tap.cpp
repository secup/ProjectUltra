#include "sim/fading_tap.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <numbers>

#include "base/units.hpp"

namespace ultra::sim {

namespace {

// Linear interpolation of a tone of frequency f at interval T errs by at most (pi f T)^2 / 2 of
// its amplitude; -60 dB (1e-3) over content up to 4 sigma_f = 2 * spread_hz sets T.
constexpr double kInterpolationError = 1e-3;

std::size_t intervalFor(double spread_hz) {
    const double highest_hz = 2.0 * spread_hz;
    const double interval_s =
        std::sqrt(2.0 * kInterpolationError) / (std::numbers::pi * highest_hz);
    return std::max<std::size_t>(1, static_cast<std::size_t>(interval_s * kSampleRateHz));
}

// A Gaussian impulse response whose power response is a Gaussian of standard deviation sigma_f:
// time standard deviation 1 / (2 sqrt(2) pi sigma_f), kept to +-4 of it, unit energy.
std::vector<double> gaussianFilter(double spread_hz, std::size_t interval_samples) {
    const double sigma_f = spread_hz / 2.0;
    const double sigma_t = 1.0 / (2.0 * std::numbers::sqrt2 * std::numbers::pi * sigma_f);
    const double step_s = static_cast<double>(interval_samples) / kSampleRateHz;
    const auto half = static_cast<std::ptrdiff_t>(std::ceil(4.0 * sigma_t / step_s));
    std::vector<double> filter;
    double energy = 0.0;
    for (std::ptrdiff_t k = -half; k <= half; ++k) {
        const double t = static_cast<double>(k) * step_s;
        filter.push_back(std::exp(-t * t / (2.0 * sigma_t * sigma_t)));
        energy += filter.back() * filter.back();
    }
    for (double& tap : filter)
        tap /= std::sqrt(energy);
    return filter;
}

}  // namespace

DopplerProcess::DopplerProcess(double spread_hz, Random random)
    : random_(random),
      interval_samples_(intervalFor(spread_hz)),
      filter_(gaussianFilter(spread_hz, interval_samples_)),
      history_(filter_.size()) {
    assert(spread_hz > 0.0);
    // A full history makes the process stationary from its first value.
    for (std::complex<double>& value : history_)
        value = random_.complexGaussian();
}

std::complex<double> DopplerProcess::next() {
    history_[head_] = random_.complexGaussian();
    head_ = (head_ + 1) % history_.size();
    std::complex<double> sum = 0.0;
    std::size_t index = head_;
    for (const double tap : filter_) {
        sum += tap * history_[index];
        index = (index + 1) % history_.size();
    }
    return sum;
}

FadingTap::FadingTap(double spread_hz, Random random) {
    if (spread_hz <= 0.0) {
        from_ = to_ = current_ = random.complexGaussian();
        return;
    }
    process_.emplace(spread_hz, random);
    from_ = process_->next();
    to_ = process_->next();
    current_ = from_;
}

std::complex<double> FadingTap::step() {
    if (!process_) return current_;
    const std::size_t interval = process_->intervalSamples();
    const double fraction = static_cast<double>(position_) / static_cast<double>(interval);
    current_ = from_ + (to_ - from_) * fraction;
    if (++position_ == interval) {
        position_ = 0;
        from_ = to_;
        to_ = process_->next();
    }
    return current_;
}

}  // namespace ultra::sim

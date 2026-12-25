#include "rx/sense_lines.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>

#include "dsp/gamma_law.hpp"

namespace ultra::rx {
namespace {

// Neighbouring Hann bins correlate by 4/9 in power: eight hold 8 / (1 + 2 x 4/9 x 7/8) = 4.5
// independent ones. Their median is read as the middle one of five, whose rank follows Beta(3, 3).
double medianDensity(double u) {
    return 30.0 * u * u * (1.0 - u) * (1.0 - u);
}

// P(a bin > ratio x the median of its neighbours), each a Gamma(shape) average.
double chanceOver(std::size_t shape, double ratio) {
    // Steps even in log u below one half, where the tail comes from low medians, even in u above.
    constexpr int kSteps = 48;
    constexpr double kLowest = 1e-6;
    double chance = 0.0;
    const auto add = [&](double from, double to) {
        const double u = 0.5 * (from + to);
        const double median = dsp::gammaTailQuantile(shape, 1.0 - u);
        chance += (to - from) * medianDensity(u) * dsp::gammaTail(shape, ratio * median);
    };
    const double step = std::pow(0.5 / kLowest, 1.0 / kSteps);
    double from = kLowest;
    for (int i = 0; i < kSteps; ++i, from *= step)
        add(from, from * step);
    for (int i = 0; i < kSteps; ++i)
        add(0.5 + 0.5 * i / kSteps, 0.5 + 0.5 * (i + 1) / kSteps);
    return chance;
}

float medianOf(std::span<const float> side) {
    std::array<float, kLineSideBins> values{};
    std::ranges::copy(side, values.begin());
    std::ranges::nth_element(values, values.begin() + kLineSideBins / 2);
    return values[kLineSideBins / 2];
}

}  // namespace

// Hann spectra half a length apart correlate by 1/36 in power: n are worth n / (1 + 2/36). The
// mean of m independent bins varies by 1 / m of its square, and weights that vary by v leave 1 /
// (1 + v) of an average's worth.
std::size_t independentSpectra(std::size_t frames, std::size_t bins) {
    const double independent_bins = static_cast<double>(bins) / (1.0 + 8.0 / 9.0);
    const double worth =
        static_cast<double>(frames) / (1.0 + 2.0 / 36.0) / (1.0 + 1.0 / independent_bins);
    return std::max<std::size_t>(1, static_cast<std::size_t>(worth));
}

double lineThreshold(std::size_t frames, std::size_t bins, double chance) {
    const std::size_t shape = independentSpectra(frames, bins);
    double low = 1.0;
    double high = 2.0;
    while (chanceOver(shape, high) > chance)
        high *= 2.0;
    constexpr int kHalvings = 30;
    for (int i = 0; i < kHalvings; ++i) {
        const double middle = 0.5 * (low + high);
        (chanceOver(shape, middle) > chance ? low : high) = middle;
    }
    return high;
}

std::optional<float> noiseAbout(std::span<const float> spectrum, std::size_t bin) {
    constexpr std::size_t kReach = kLineGuardBins + kLineSideBins;
    std::optional<float> noise;
    if (bin >= kReach) noise = medianOf(spectrum.subspan(bin - kReach, kLineSideBins));
    if (bin + kReach < spectrum.size())
        noise = std::max(noise.value_or(0.0F),
                         medianOf(spectrum.subspan(bin + kLineGuardBins + 1, kLineSideBins)));
    return noise;
}

SpectrumBlocks::SpectrumBlocks(std::size_t bins, std::size_t blocks, std::size_t first,
                               std::size_t end)
    : blocks_(blocks),
      first_(first),
      end_(end),
      open_(bins),
      newest_(bins),
      ring_(bins * blocks),
      window_(bins) {
    assert(first < end);
}

float SpectrumBlocks::add(std::span<const float> power, std::size_t from) {
    assert(end_ <= power.size() && from + open_.size() <= power.size());
    float total = 0.0F;
    for (std::size_t k = first_; k < end_; ++k)
        total += power[k];
    if (!(total > 0.0F)) return 0.0F;
    const float scale = static_cast<float>(end_ - first_) / total;
    for (std::size_t k = 0; k < open_.size(); ++k)
        open_[k] += power[from + k] * scale;
    return scale;
}

void SpectrumBlocks::close() {
    const auto row = closed_ % blocks_ * open_.size();
    std::ranges::copy(open_, ring_.begin() + static_cast<std::ptrdiff_t>(row));
    newest_ = open_;
    std::ranges::fill(open_, 0.0F);
    ++closed_;
    std::ranges::fill(window_, 0.0F);
    for (std::size_t i = 0; i < ring_.size(); ++i)
        window_[i % window_.size()] += ring_[i];
}

void SpectrumBlocks::reset() {
    closed_ = 0;
    std::ranges::fill(open_, 0.0F);
    std::ranges::fill(ring_, 0.0F);
}

}  // namespace ultra::rx

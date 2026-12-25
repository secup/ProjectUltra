#include "rx/sense_level.hpp"

#include <algorithm>
#include <cmath>

#include "base/units.hpp"
#include "rx/sense_spectrum.hpp"

namespace ultra::rx {
namespace {

// How far noise itself may rise and still be noise: 1 dB a second over the 3 s that the newest
// memory of it may be old (fading on the band's noise). An AGC whose gain grows by e in 0.75 s
// or more creeps back by less than this between two compared levels, a lower quartile and a median
// 0.26 s apart; a faster one is back before the memory ends.
constexpr double kNoiseRiseDb = 3.0;

// A rise that stays is the band's new noise once it outlasts every key-down: this modem's longest
// is 20.5 s, and no mode that takes turns sends longer.
constexpr double kLongestSignalS = 30.0;

// The normal law's level at `chance`, one tail, by bisection.
double normalQuantile(double chance) {
    double low = 0.0;
    double high = 20.0;
    constexpr int kHalvings = 50;
    for (int i = 0; i < kHalvings; ++i) {
        const double middle = 0.5 * (low + high);
        (0.5 * std::erfc(middle / std::sqrt(2.0)) > chance ? low : high) = middle;
    }
    return high;
}

float medianOf(std::array<float, 8> values) {
    std::ranges::nth_element(values, values.begin() + values.size() / 2);
    return values[values.size() / 2];
}

}  // namespace

LevelSense::LevelSense(std::size_t frames, std::size_t bins, double chance)
    : powers_(2 * frames), ordered_(2 * frames) {
    // One spectrum's band power spreads by 1 / sqrt(independent bins), neighbours correlated by
    // 4/9; the lower quartile of n readings spreads by 1.36 / sqrt(n) times that. The noise's
    // memory, a highest of medians, only reads higher.
    const double one = std::sqrt((1.0 + 8.0 / 9.0) / static_cast<double>(bins));
    const double quartile = 1.36 * one / std::sqrt(static_cast<double>(powers_.size()));
    limit_ = powerRatioFromDb(kNoiseRiseDb) * std::exp(normalQuantile(chance) * quartile);
    const double block_s = static_cast<double>(frames * kSenseHopSamples) / kSampleRateHz;
    hold_blocks_ = static_cast<std::size_t>(kLongestSignalS / block_s);
}

void LevelSense::add(float power) {
    powers_[count_++ % powers_.size()] = power;
}

void LevelSense::pause() {
    count_ = 0;
    before_.fill(0.0F);
    strength_ = 0.0;
    fell_ = false;
}

void LevelSense::forget() {
    levels_held_ = 0;
    steps_learned_ = 0;
    raised_blocks_ = 0;
}

float LevelSense::noise() const {
    const std::size_t held = std::min(steps_learned_, kSteps);
    return held == 0 ? 0.0F : *std::max_element(steps_.begin(), steps_.begin() + held);
}

void LevelSense::learn(float level) {
    levels_[levels_held_++] = level;
    if (levels_held_ < kBlocksAStep) return;
    levels_held_ = 0;
    steps_[steps_learned_++ % kSteps] = medianOf(levels_);
}

// A crash is short: it lifts fewer than three quarters of a third of a second's spectra. A signal
// lifts them all.
void LevelSense::close(bool quiet) {
    strength_ = 0.0;
    fell_ = false;
    if (count_ < powers_.size()) return;
    ordered_ = powers_;
    std::ranges::sort(ordered_);
    const float low = ordered_[ordered_.size() / 4];
    const float middle = ordered_[ordered_.size() / 2];
    const float high = ordered_[3 * ordered_.size() / 4];
    const float known = noise();
    float& before = before_[closed_++ % kBlocksBefore];
    if (known > 0.0F) {
        // A rise once begun is held against the noise alone.
        strength_ = low / (raised_blocks_ > 0 ? known : std::max(known, before)) / limit_;
        if (steps_learned_ < kSteps && high * limit_ < known) {
            fell_ = true;
            forget();
        }
    }
    before = middle;
    if (strength_ > 1.0) {
        if (++raised_blocks_ >= hold_blocks_) forget();
        return;
    }
    raised_blocks_ = 0;
    if (quiet) learn(middle);
}

}  // namespace ultra::rx

#include "tx/stop_tail.hpp"

#include <cmath>
#include <cstddef>
#include <numbers>
#include <span>
#include <vector>

#include "tx/band_filter.hpp"

namespace ultra::tx {

namespace {

// The burst's sample at n, zero past its end.
float sampleAt(std::span<const float> audio, std::size_t n) {
    return n < audio.size() ? audio[n] : 0.0F;
}

// The fade at m samples into it, over `length`: a raised cosine from 1 to 0, sampled at the
// midpoints so its first and last values are inside (0, 1).
double fade(std::size_t m, std::size_t length) {
    const double phase =
        std::numbers::pi * (static_cast<double>(m) + 0.5) / static_cast<double>(length);
    return 0.5 * (1.0 + std::cos(phase));
}

}  // namespace

std::vector<float> stopTail(std::span<const float> audio, std::size_t boundary,
                            std::span<const float> taps) {
    if (taps.empty()) return {};
    const std::size_t half = (taps.size() - 1) / 2;
    const std::size_t length = taps.size();
    const std::size_t samples = stopTailSamples(taps.size());
    // c over [boundary + D, boundary + 3 D + 2 K): past that, its filtered form is zero on the
    // tail (the taps reach D either side, the tail ends at boundary + 2 D + 2 K).
    const std::size_t from = boundary + half;
    std::vector<float> c(samples);
    for (std::size_t m = 0; m < c.size(); ++m) {
        const double w = m < length ? fade(m, length) : 0.0;
        c[m] = static_cast<float>((w - 1.0) * sampleAt(audio, from + m));
    }
    // filtered.samples[lead + i] is (h * c) at from + i; lead == D, so the tail's first sample,
    // `boundary`, is filtered.samples[0].
    const BandFiltered filtered = filterBand(c, taps);
    std::vector<float> tail(samples);
    for (std::size_t i = 0; i < 2 * half + length; ++i)
        tail[i] = sampleAt(audio, boundary + i) + filtered.samples[i];
    // Past the fade's reach the output is the residue x - Hx, already in the whole burst's
    // emission; the same fade over it takes it to zero without a step.
    for (std::size_t m = 0; m < length; ++m) {
        const std::size_t i = 2 * half + length + m;
        tail[i] = static_cast<float>(fade(m, length) *
                                     (sampleAt(audio, boundary + i) + filtered.samples[i]));
    }
    return tail;
}

}  // namespace ultra::tx

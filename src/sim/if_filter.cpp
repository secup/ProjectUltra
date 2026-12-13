#include "sim/if_filter.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "dsp/kaiser.hpp"

namespace ultra::sim {

namespace {

// An ideal band filter between f1 and f2 (cycles per sample), Kaiser-windowed: its response
// passes 0.5 at each cutoff, so the cutoffs are the -6 dB edges.
std::vector<dsp::Complex> windowedBandTaps(std::size_t length, double f1, double f2, double beta) {
    const dsp::KaiserWindow window(beta);
    const double centre = static_cast<double>(length - 1) / 2.0;
    auto lowpass = [](double f, double t) {
        return t == 0.0 ? 2.0 * f
                        : std::sin(2.0 * std::numbers::pi * f * t) / (std::numbers::pi * t);
    };
    std::vector<dsp::Complex> taps(length);
    for (std::size_t n = 0; n < length; ++n) {
        const double t = static_cast<double>(n) - centre;
        const double tap = (lowpass(f2, t) - lowpass(f1, t)) * window(t / centre);
        taps[n] = dsp::Complex(static_cast<float>(tap), 0.0f);
    }
    return taps;
}

}  // namespace

double ifFilterWorstError(std::span<const dsp::Complex> taps, const IfFilterConfig& config,
                          double sample_rate_hz) {
    std::size_t length = 1;
    while (length < 8 * taps.size())
        length *= 2;
    std::vector<dsp::Complex> spectrum(length);
    std::copy(taps.begin(), taps.end(), spectrum.begin());
    dsp::Fft(length).forward(spectrum);
    const double half = config.transition_hz / 2.0;
    double worst = 0.0;
    for (std::size_t k = 0; k <= length / 2; ++k) {
        const double f = sample_rate_hz * static_cast<double>(k) / static_cast<double>(length);
        const double magnitude = std::abs(spectrum[k]);
        if (f >= config.low_hz + half && f <= config.high_hz - half) {
            worst = std::max(worst, std::abs(magnitude - 1.0));
        } else if (f <= config.low_hz - half || f >= config.high_hz + half) {
            worst = std::max(worst, magnitude);
        }
    }
    return worst;
}

bool isValid(const IfFilterConfig& config, double sample_rate_hz) {
    if (!std::isfinite(sample_rate_hz) || !(sample_rate_hz > 0.0)) return false;
    const double half = config.transition_hz / 2.0;
    if (!std::isfinite(config.low_hz) || !std::isfinite(config.high_hz) ||
        !std::isfinite(config.transition_hz) || !(config.transition_hz > 0.0) ||
        !(config.low_hz - half > 0.0) || !(config.high_hz - config.low_hz > config.transition_hz) ||
        !(config.high_hz + half < sample_rate_hz / 2.0))
        return false;
    // The length limit, twice the odd estimate, within the cap: compared as doubles, before any
    // conversion to a size.
    const double estimate =
        dsp::kaiserLengthEstimate(kIfStopbandDb, config.transition_hz / sample_rate_hz);
    return std::isfinite(estimate) &&
           2.0 * (std::ceil(estimate) + 1.0) <= static_cast<double>(kMaxIfFilterTaps);
}

std::optional<IfFilter> IfFilter::design(const IfFilterConfig& config, double sample_rate_hz) {
    if (!isValid(config, sample_rate_hz)) return std::nullopt;
    const double beta = dsp::kaiserBeta(kIfStopbandDb);
    const double limit_error = std::pow(10.0, -kIfStopbandDb / 20.0);
    const double estimate =
        dsp::kaiserLengthEstimate(kIfStopbandDb, config.transition_hz / sample_rate_hz);
    auto length = static_cast<std::size_t>(std::ceil(estimate));
    length += length % 2 == 0 ? 1 : 0;
    const std::size_t length_limit = 2 * length;
    const double f1 = config.low_hz / sample_rate_hz;
    const double f2 = config.high_hz / sample_rate_hz;
    for (; length <= length_limit; length += 2) {
        std::vector<dsp::Complex> taps = windowedBandTaps(length, f1, f2, beta);
        if (ifFilterWorstError(taps, config, sample_rate_hz) <= limit_error)
            return IfFilter(config, std::move(taps));
    }
    return std::nullopt;
}

}  // namespace ultra::sim

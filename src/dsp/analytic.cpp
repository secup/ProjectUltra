#include "dsp/analytic.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <numbers>

namespace ultra::dsp {

namespace {

// The zeroth-order modified Bessel function of the first kind, by its power series; the terms
// fall below double precision long before 64 for any Kaiser beta in use (beta < 20).
double besselI0(double x) {
    double sum = 1.0;
    double term = 1.0;
    for (int k = 1; k < 64; ++k) {
        const double ratio = x / (2.0 * k);
        term *= ratio * ratio;
        sum += term;
    }
    return sum;
}

// Kaiser's beta for a stopband attenuation in dB (Kaiser, 1974).
double kaiserBeta(double attenuation_db) {
    if (attenuation_db > 50.0) return 0.1102 * (attenuation_db - 8.7);
    if (attenuation_db >= 21.0) {
        const double a = attenuation_db - 21.0;
        return 0.5842 * std::pow(a, 0.4) + 0.07886 * a;
    }
    return 0.0;
}

// Kaiser's length estimate for a transition width, rounded up to the next odd length: a
// Hilbert transformer of odd length has its zeros at 0 Hz and Nyquist, where they belong.
std::size_t kaiserOddLength(double attenuation_db, double transition_width_hz,
                            double sample_rate_hz) {
    const double normalized_width = transition_width_hz / sample_rate_hz;
    const double estimate = (attenuation_db - 7.95) / (14.36 * normalized_width) + 1.0;
    const auto length = static_cast<std::size_t>(std::ceil(estimate));
    return length % 2 == 1 ? length : length + 1;
}

// A unit impulse plus a Kaiser-windowed Hilbert transformer, odd length, centred.
std::vector<Complex> windowedHilbertTaps(std::size_t length, double beta) {
    const auto centre = static_cast<std::ptrdiff_t>(length / 2);
    std::vector<Complex> taps(length);
    for (std::size_t n = 0; n < length; ++n) {
        const std::ptrdiff_t k = static_cast<std::ptrdiff_t>(n) - centre;
        if (k % 2 == 0) continue;  // the ideal Hilbert response is zero at even lags
        const double position = static_cast<double>(k) / static_cast<double>(centre);
        const double window =
            besselI0(beta * std::sqrt(1.0 - position * position)) / besselI0(beta);
        const double hilbert = 2.0 / (std::numbers::pi * static_cast<double>(k));
        taps[n] = Complex(0.0f, static_cast<float>(window * hilbert));
    }
    taps[static_cast<std::size_t>(centre)] = Complex(1.0f, 0.0f);
    return taps;
}

// The largest |H(-f)| / |H(f)| over the design's band, read from the taps' spectrum on a grid
// eight times finer than their length resolves.
double worstImageRatio(std::span<const Complex> taps, const AnalyticDesign& design,
                       double sample_rate_hz) {
    std::size_t length = 1;
    while (length < 8 * taps.size())
        length *= 2;
    std::vector<Complex> spectrum(length);
    std::copy(taps.begin(), taps.end(), spectrum.begin());
    Fft(length).forward(spectrum);
    const double bin_hz = sample_rate_hz / static_cast<double>(length);
    const auto first = static_cast<std::size_t>(std::ceil(design.transition_hz / bin_hz));
    const std::size_t last = length / 2 - first;
    double worst = 0.0;
    for (std::size_t k = first; k <= last; ++k) {
        worst = std::max(
            worst, static_cast<double>(std::abs(spectrum[length - k]) / std::abs(spectrum[k])));
    }
    return worst;
}

}  // namespace

std::vector<Complex> analyticTaps(const AnalyticDesign& design, double sample_rate_hz) {
    assert(design.transition_hz > 0.0 && design.stopband_db > 0.0);
    // The Hilbert response swings from +j to -j across 0 Hz, so the transition is
    // 2 * transition_hz wide; an image then sits at the Hilbert ripple over the passband's 2,
    // which is a lowpass design's ripple at the same attenuation. Kaiser's length is an estimate,
    // so the length grows until the measured response keeps the promise.
    const double beta = kaiserBeta(design.stopband_db);
    const double ratio_limit = std::pow(10.0, -design.stopband_db / 20.0);
    std::size_t length =
        kaiserOddLength(design.stopband_db, 2.0 * design.transition_hz, sample_rate_hz);
    const std::size_t length_limit = 2 * length;
    std::vector<Complex> taps = windowedHilbertTaps(length, beta);
    while (worstImageRatio(taps, design, sample_rate_hz) > ratio_limit) {
        length += 2;
        assert(length <= length_limit);
        taps = windowedHilbertTaps(length, beta);
    }
    return taps;
}

AnalyticFilter::AnalyticFilter(const AnalyticDesign& design, double sample_rate_hz)
    : fir_(analyticTaps(design, sample_rate_hz)),
      delay_(fir_.tapCount() / 2 + fir_.blockSamples()) {}

Complex AnalyticFilter::step(float input) {
    return fir_.step(Complex(input, 0.0f));
}

void AnalyticFilter::process(std::span<const float> input, std::span<Complex> output) {
    assert(output.size() == input.size());
    for (std::size_t i = 0; i < input.size(); ++i)
        output[i] = step(input[i]);
}

}  // namespace ultra::dsp

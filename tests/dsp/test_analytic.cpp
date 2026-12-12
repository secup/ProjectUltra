#include <cmath>
#include <numbers>
#include <random>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"

namespace ultra::dsp {

namespace {

constexpr AnalyticDesign kDesign{.transition_hz = 100.0, .stopband_db = 60.0};

struct ToneResponse {
    double positive;  // amplitude at +f per unit cosine amplitude
    double image;     // amplitude at -f
};

// The filter's steady-state response to cos(2 pi f t). One second of output holds an integer
// number of cycles of every integer-Hz tone and of its image, so projecting onto e^(+-j w n)
// separates the two exactly.
ToneResponse toneResponse(double frequency_hz) {
    AnalyticFilter filter(kDesign, kSampleRateHz);
    // Steady state once the whole filter holds the tone: the block latency plus every tap,
    // which twice the delay (block + half the taps) covers.
    const auto settle = static_cast<int>(2 * filter.delaySamples());
    const int measured = static_cast<int>(kSampleRateHz);
    const double omega = 2.0 * std::numbers::pi * frequency_hz / kSampleRateHz;
    std::complex<double> positive = 0.0;
    std::complex<double> image = 0.0;
    for (int n = 0; n < settle + measured; ++n) {
        const Complex out = filter.step(static_cast<float>(std::cos(omega * n)));
        if (n < settle) continue;
        const double phase = omega * (n - settle);
        positive += std::complex<double>(out) * std::polar(1.0, -phase);
        image += std::complex<double>(out) * std::polar(1.0, phase);
    }
    return {std::abs(positive) / measured, std::abs(image) / measured};
}

}  // namespace

ULTRA_TEST(analyticRealPartIsDelayedInput) {
    std::mt19937 rng(23);
    std::uniform_real_distribution<float> uniform(-1.0f, 1.0f);
    std::vector<float> input(20000);
    for (float& sample : input)
        sample = uniform(rng);
    AnalyticFilter filter(kDesign, kSampleRateHz);
    std::vector<Complex> output(input.size());
    filter.process(input, output);
    const std::size_t delay = filter.delaySamples();
    for (std::size_t n = delay; n < input.size(); ++n) {
        // The real part passes through the FFTs untouched but for float round-off.
        CHECK_NEAR(output[n].real(), input[n - delay], 1e-4);
    }
}

ULTRA_TEST(analyticRejectsImageAcrossBand) {
    // The design's promise: from transition_hz to Nyquist - transition_hz the image sits at most
    // 10^(-stopband_db / 20) below the tone, and the tone keeps unit amplitude within that ripple.
    const double ripple = std::pow(10.0, -kDesign.stopband_db / 20.0);
    for (const double frequency_hz : {100.0, 150.0, 300.0, 1000.0, 2900.0, 12000.0, 23900.0}) {
        const ToneResponse response = toneResponse(frequency_hz);
        CHECK(response.image <= ripple * response.positive);
        CHECK_NEAR(response.positive, 1.0, ripple);
    }
}

ULTRA_TEST(analyticImageGrowsInsideTransition) {
    // Below the transition edge the promise does not hold: the test above can fail.
    const double ripple = std::pow(10.0, -kDesign.stopband_db / 20.0);
    const ToneResponse response = toneResponse(10.0);
    CHECK(response.image > ripple * response.positive);
}

}  // namespace ultra::dsp

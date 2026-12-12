#include <cmath>
#include <complex>
#include <numbers>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "sim/fading_tap.hpp"

namespace ultra::sim {

namespace {

// ITU Poor's spread: the statistics below scale with the coherence time, so one spread covers
// every profile at the same cost.
constexpr double kSpreadHz = 1.0;
constexpr double kDurationS = 2000.0;

struct Statistics {
    std::vector<std::complex<double>> values;
    double interval_s;
};

Statistics runProcess(unsigned seed) {
    DopplerProcess process(kSpreadHz, Random(seed));
    const double interval_s = static_cast<double>(process.intervalSamples()) / kSampleRateHz;
    std::vector<std::complex<double>> values(static_cast<std::size_t>(kDurationS / interval_s));
    for (std::complex<double>& value : values)
        value = process.next();
    return {values, interval_s};
}

std::complex<double> autocorrelation(const std::vector<std::complex<double>>& values,
                                     std::size_t lag) {
    std::complex<double> sum = 0.0;
    for (std::size_t n = 0; n + lag < values.size(); ++n)
        sum += values[n + lag] * std::conj(values[n]);
    return sum / static_cast<double>(values.size() - lag);
}

// R(tau) = exp(-tau^2 / (2 s^2)) with s = 1 / (2 pi sigma_f). An estimate over a duration D
// errs by about sqrt(integral |R|^2 / D) = sqrt(sqrt(pi) s / D).
double correlationTimeS() {
    return 1.0 / (2.0 * std::numbers::pi * (kSpreadHz / 2.0));
}
double standardError() {
    return std::sqrt(std::sqrt(std::numbers::pi) * correlationTimeS() / kDurationS);
}

}  // namespace

ULTRA_TEST(dopplerProcessHasUnitPower) {
    const Statistics run = runProcess(3);
    CHECK_NEAR(autocorrelation(run.values, 0).real(), 1.0, 4.0 * standardError());
}

ULTRA_TEST(dopplerProcessHasGaussianSpectrum) {
    // The Gaussian Doppler spectrum of spread 2 sigma_f has the autocorrelation
    // exp(-2 pi^2 sigma_f^2 tau^2); checked at one and two correlation times.
    const Statistics run = runProcess(4);
    const double sigma_f = kSpreadHz / 2.0;
    for (const double multiple : {1.0, 2.0}) {
        const auto lag =
            static_cast<std::size_t>(std::llround(multiple * correlationTimeS() / run.interval_s));
        const double tau = static_cast<double>(lag) * run.interval_s;
        const double expected =
            std::exp(-2.0 * std::numbers::pi * std::numbers::pi * sigma_f * sigma_f * tau * tau);
        const std::complex<double> measured = autocorrelation(run.values, lag);
        CHECK_NEAR(measured.real(), expected, 4.0 * standardError());
        CHECK_NEAR(measured.imag(), 0.0, 4.0 * standardError());
    }
}

ULTRA_TEST(dopplerProcessHasRayleighEnvelope) {
    // P(|g|^2 < x) = 1 - e^-x. The indicator decorrelates no slower than |g|^2, so half the
    // power estimate's effective sample count is a safe one.
    const Statistics run = runProcess(5);
    const double threshold = 0.1;
    const double expected = 1.0 - std::exp(-threshold);
    std::size_t below = 0;
    for (const std::complex<double>& value : run.values)
        below += std::norm(value) < threshold;
    const double effective = kDurationS / (2.0 * std::sqrt(std::numbers::pi) * correlationTimeS());
    const double measured = static_cast<double>(below) / static_cast<double>(run.values.size());
    CHECK_NEAR(measured, expected, 4.0 * std::sqrt(expected * (1.0 - expected) / effective));
}

ULTRA_TEST(fadingTapInterpolatesTheProcess) {
    DopplerProcess process(kSpreadHz, Random(9));
    FadingTap tap(kSpreadHz, Random(9));
    const std::size_t interval = process.intervalSamples();
    std::complex<double> previous = process.next();
    for (int value = 0; value < 5; ++value) {
        const std::complex<double> next = process.next();
        for (std::size_t i = 0; i < interval; ++i) {
            const double fraction = static_cast<double>(i) / static_cast<double>(interval);
            CHECK_NEAR(std::abs(tap.step() - (previous + (next - previous) * fraction)), 0.0,
                       1e-12);
        }
        previous = next;
    }
}

ULTRA_TEST(zeroSpreadIsAConstantGain) {
    FadingTap tap(0.0, Random(11));
    const std::complex<double> first = tap.step();
    for (int i = 0; i < 1000; ++i)
        CHECK(tap.step() == first);
}

}  // namespace ultra::sim

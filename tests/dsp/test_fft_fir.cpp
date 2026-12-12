#include <cmath>
#include <numbers>
#include <random>
#include <vector>

#include "check.hpp"
#include "dsp/fft.hpp"
#include "dsp/fir.hpp"

namespace ultra::dsp {

namespace {

std::vector<Complex> randomSignal(std::size_t length, unsigned seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> uniform(-1.0f, 1.0f);
    std::vector<Complex> signal(length);
    for (Complex& sample : signal)
        sample = Complex(uniform(rng), uniform(rng));
    return signal;
}

std::vector<Complex> directDft(const std::vector<Complex>& x) {
    const std::size_t n = x.size();
    std::vector<Complex> out(n);
    for (std::size_t k = 0; k < n; ++k) {
        std::complex<double> sum = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            const double angle =
                -2.0 * std::numbers::pi * static_cast<double>(k * i % n) / static_cast<double>(n);
            sum += std::complex<double>(x[i]) * std::polar(1.0, angle);
        }
        out[k] = Complex(sum);
    }
    return out;
}

// Float FFT round-off grows as epsilon * log2(N) relative to the signal's norm; for |x| <= 1 and
// N <= 64 that is below 1e-5 of sqrt(N), so a 1e-4 bound separates round-off from any real fault.
constexpr double kFftRoundOffBound = 1e-4;

}  // namespace

ULTRA_TEST(fftMatchesDirectDft) {
    for (const std::size_t length : {12u, 64u}) {
        std::vector<Complex> data = randomSignal(length, 7);
        const std::vector<Complex> expected = directDft(data);
        Fft(length).forward(data);
        for (std::size_t k = 0; k < length; ++k) {
            CHECK_NEAR(std::abs(data[k] - expected[k]), 0.0, kFftRoundOffBound);
        }
    }
}

ULTRA_TEST(inverseFftUndoesForward) {
    const std::vector<Complex> original = randomSignal(256, 11);
    std::vector<Complex> data = original;
    const Fft fft(256);
    fft.forward(data);
    fft.inverse(data);
    for (std::size_t i = 0; i < data.size(); ++i) {
        CHECK_NEAR(std::abs(data[i] - original[i]), 0.0, kFftRoundOffBound);
    }
}

ULTRA_TEST(fftFirIsDelayedConvolution) {
    const std::vector<Complex> taps = randomSignal(37, 3);
    const std::vector<Complex> input = randomSignal(1000, 5);
    FftFir fir(taps);
    std::vector<Complex> output(input.size());
    fir.process(input, output);
    const std::size_t delay = fir.blockSamples();
    for (std::size_t n = 0; n < input.size(); ++n) {
        std::complex<double> expected = 0.0;
        for (std::size_t k = 0; k < taps.size() && k + delay <= n; ++k) {
            expected += std::complex<double>(taps[k]) * std::complex<double>(input[n - k - delay]);
        }
        CHECK_NEAR(std::abs(std::complex<double>(output[n]) - expected), 0.0,
                   kFftRoundOffBound * 10.0);  // 37 taps: up to 37 rounded terms per sample
    }
}

ULTRA_TEST(fftFirIgnoresChunking) {
    const std::vector<Complex> taps = randomSignal(101, 13);
    const std::vector<Complex> input = randomSignal(5000, 17);
    std::vector<Complex> whole(input.size());
    FftFir(taps).process(input, whole);
    for (const std::size_t chunk : {1u, 7u, 333u}) {
        FftFir fir(taps);
        std::vector<Complex> chunked(input.size());
        for (std::size_t start = 0; start < input.size(); start += chunk) {
            const std::size_t count = std::min(chunk, input.size() - start);
            fir.process(std::span(input).subspan(start, count),
                        std::span(chunked).subspan(start, count));
        }
        CHECK(chunked == whole);  // bit for bit
    }
}

}  // namespace ultra::dsp

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <stdexcept>
#include <vector>

#include "check.hpp"
#include "dsp/fft.hpp"
#include "dsp/fir.hpp"
#include "uniform.hpp"

namespace ultra::dsp {

namespace {

std::vector<Complex> randomSignal(std::size_t length, std::uint64_t seed) {
    std::vector<Complex> signal(length);
    for (Complex& sample : signal) {
        const float re = test::uniformSample(seed);
        sample = Complex(re, test::uniformSample(seed));
    }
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

// Whether every prime factor of n is 2, 3 or 5 (0 is not: it has no factorisation).
bool smooth(std::size_t n) {
    if (n == 0) return false;
    for (const std::size_t p : {2U, 3U, 5U})
        while (n % p == 0)
            n /= p;
    return n == 1;
}

ULTRA_TEST(theFastLengthIsTheSmallestSmoothLengthAtLeastN) {
    static_assert(fastLength(0) == 1 && fastLength(7) == 8 && fastLength(11) == 12);
    CHECK(fastLength(1) == 1 && fastLength(13) == 15 && fastLength(17) == 18 &&
          fastLength(31) == 32 && fastLength(97) == 100 && fastLength(1000) == 1000);
    // The robust bursts' peak-control lengths: 2^12 * 11^2, 2^12 * 181 and 2^11 * 5 * 73.
    CHECK(fastLength(495616) == 497664);
    CHECK(fastLength(741376) == 746496);
    CHECK(fastLength(747520) == 750000);
    for (std::size_t n = 1; n <= 5000; ++n) {
        const std::size_t m = fastLength(n);
        bool smallest = m >= n && smooth(m);
        for (std::size_t k = n; smallest && k < m; ++k)
            smallest = !smooth(k);
        if (!smallest) std::printf("fastLength(%zu) = %zu\n", n, m);
        CHECK(smallest);
    }
    CHECK(fastLength(kMaxFastLength) == kMaxFastLength);
    bool refused = false;
    try {
        (void)fastLength(kMaxFastLength + 1);
    } catch (const std::invalid_argument&) {
        refused = true;
    }
    CHECK(refused);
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

// The double transform is double underneath (tx's release bound certifies with it): at the
// certified read's 65,536 points its round trip stays within double's round-off (epsilon 1.1e-16
// times log2 N, a few 1e-15 of a unit signal; 1e-12 leaves room), where float's own is about
// 1e-7, far over it.
ULTRA_TEST(theDoubleFftRoundTripsAtDoublePrecision) {
    constexpr std::size_t kLength = 65536;
    const std::vector<Complex> signal = randomSignal(kLength, 13);
    std::vector<DoubleFft::Value> wide(signal.begin(), signal.end());
    std::vector<Complex> narrow = signal;
    const DoubleFft wide_fft(kLength);
    const Fft narrow_fft(kLength);
    wide_fft.forward(wide);
    wide_fft.inverse(wide);
    narrow_fft.forward(narrow);
    narrow_fft.inverse(narrow);
    double wide_error = 0.0;
    double narrow_error = 0.0;
    std::size_t non_finite = 0;  // std::max drops a NaN, so the maxima alone would miss one
    for (std::size_t i = 0; i < kLength; ++i) {
        const double wide_i = std::abs(wide[i] - DoubleFft::Value(signal[i]));
        const auto narrow_i = static_cast<double>(std::abs(narrow[i] - signal[i]));
        non_finite += std::isfinite(wide_i) && std::isfinite(narrow_i) ? 0U : 1U;
        wide_error = std::max(wide_error, wide_i);
        narrow_error = std::max(narrow_error, narrow_i);
    }
    CHECK(non_finite == 0);
    CHECK(wide_error < 1e-12);
    CHECK(narrow_error > 1e-9);
}

ULTRA_TEST(theDoubleFftMatchesDirectDft) {
    const std::vector<Complex> signal = randomSignal(64, 7);
    const std::vector<Complex> rounded = directDft(signal);
    std::vector<DoubleFft::Value> data(signal.begin(), signal.end());
    DoubleFft(64).forward(data);
    for (std::size_t k = 0; k < data.size(); ++k)
        CHECK_NEAR(std::abs(data[k] - DoubleFft::Value(rounded[k])), 0.0, kFftRoundOffBound);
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

// A bounded block is the same convolution at the shorter delay: 101 taps take a 256-point FFT
// (block 156) unbounded, a 128-point one (block 28) under a 40-sample bound, and no shorter FFT
// holds them, so a bound below 28 still gets 28.
ULTRA_TEST(aBoundedFftFirIsTheSameConvolutionAtItsShorterDelay) {
    const std::vector<Complex> taps = randomSignal(101, 19);
    const std::vector<Complex> input = randomSignal(3000, 23);
    CHECK(FftFir(taps).blockSamples() == 156U);
    CHECK(FftFir(taps, 156).blockSamples() == 156U);
    CHECK(FftFir(taps, 155).blockSamples() == 28U);
    CHECK(FftFir(taps, 1).blockSamples() == 28U);
    FftFir fir(taps, 40);
    std::vector<Complex> output(input.size());
    fir.process(input, output);
    const std::size_t delay = fir.blockSamples();
    for (std::size_t n = 0; n < input.size(); ++n) {
        std::complex<double> expected = 0.0;
        for (std::size_t k = 0; k < taps.size() && k + delay <= n; ++k) {
            expected += std::complex<double>(taps[k]) * std::complex<double>(input[n - k - delay]);
        }
        CHECK_NEAR(std::abs(std::complex<double>(output[n]) - expected), 0.0,
                   kFftRoundOffBound * 30.0);  // 101 rounded terms per sample
    }
    std::vector<Complex> chunked(input.size());
    FftFir again(taps, 40);
    for (std::size_t start = 0; start < input.size(); start += 7) {
        const std::size_t count = std::min<std::size_t>(7, input.size() - start);
        again.process(std::span(input).subspan(start, count),
                      std::span(chunked).subspan(start, count));
    }
    CHECK(chunked == output);  // bit for bit
}

}  // namespace ultra::dsp

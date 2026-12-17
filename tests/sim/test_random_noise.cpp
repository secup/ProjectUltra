#include <cmath>
#include <cstdint>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "dsp/fft.hpp"
#include "sim/noise.hpp"
#include "sim/random.hpp"

namespace ultra::sim {

namespace {

// White noise spreads its power uniformly from DC to Nyquist.
double inBandPower(double sigma) {
    return sigma * sigma * kSnrNoiseBandwidthHz / (kSampleRateHz / 2.0);
}

}  // namespace

ULTRA_TEST(randomMatchesReferenceSequence) {
    // Golden values from an independent Python implementation of splitmix64 and xoshiro256**;
    // CI checks them on Linux, macOS and Windows.
    Random random(42);
    CHECK(random.next() == 0x15780b2e0c2ec716ULL);
    CHECK(random.next() == 0x6104d9866d113a7eULL);
    CHECK(random.next() == 0xae17533239e499a1ULL);
    CHECK(Random(42).child("fading:path1").next() == 0x8a202ed1f2579136ULL);
}

ULTRA_TEST(childStreamsAreNamedNotPositional) {
    Random parent(7);
    const std::uint64_t first = parent.child("a").next();
    parent.next();
    parent.next();
    CHECK(parent.child("a").next() == first);
    CHECK(parent.child("b").next() != first);
}

ULTRA_TEST(gaussianMoments) {
    // n draws: the mean's standard error is 1/sqrt(n), the variance's sqrt(2/n), and |z|^2 of a
    // unit-power complex Gaussian is exponential, standard error 1/sqrt(n). Bounds: 4 of them.
    constexpr int kDraws = 200000;
    const double n = kDraws;
    Random random(1);
    double sum = 0.0;
    double sum_squares = 0.0;
    double complex_power = 0.0;
    for (int i = 0; i < kDraws; ++i) {
        const double x = random.gaussian();
        sum += x;
        sum_squares += x * x;
        complex_power += std::norm(random.complexGaussian());
    }
    const double mean = sum / n;
    CHECK_NEAR(mean, 0.0, 4.0 / std::sqrt(n));
    CHECK_NEAR(sum_squares / n - mean * mean, 1.0, 4.0 * std::sqrt(2.0 / n));
    CHECK_NEAR(complex_power / n, 1.0, 4.0 / std::sqrt(n));
}

ULTRA_TEST(noiseSigmaPutsPepAtSnr) {
    const double pep_amplitude = 0.5;
    const double pep = pep_amplitude * pep_amplitude / 2.0;
    for (const double snr_db : {-12.0, 0.0, 20.0, 40.0}) {
        const double sigma = noiseSigmaForSnr(snr_db, pep_amplitude);
        const double noise = inBandPower(sigma);
        CHECK_NEAR(dbFromPowerRatio(pep / noise), snr_db, 1e-9);
    }
}

ULTRA_TEST(whiteNoiseHoldsItsShareOfTheBand) {
    // White noise's periodogram, averaged over blocks: the bins below 3 kHz hold 3000/24000 of
    // its power. 256 independent bins per block, each exponential: relative standard error
    // 1 / sqrt(256 * blocks).
    constexpr std::size_t kLength = 4096;
    constexpr int kBlocks = 64;
    const double bin_hz = kSampleRateHz / static_cast<double>(kLength);
    const auto band_bins = static_cast<std::size_t>(kSnrNoiseBandwidthHz / bin_hz);
    const double sigma = 0.3;
    Random random(5);
    const dsp::Fft fft(kLength);
    std::vector<dsp::Complex> block(kLength);
    double band_power = 0.0;
    for (int b = 0; b < kBlocks; ++b) {
        for (dsp::Complex& x : block)
            x = static_cast<float>(sigma * random.gaussian());
        fft.forward(block);
        for (std::size_t k = 0; k < band_bins; ++k) {
            band_power += std::norm(block[k]) + (k == 0 ? 0.0f : std::norm(block[kLength - k]));
        }
    }
    band_power /= static_cast<double>(kBlocks) * kLength * kLength;
    const double expected = inBandPower(sigma);
    const double relative_error = 1.0 / std::sqrt(static_cast<double>(band_bins) * kBlocks);
    CHECK_NEAR(band_power / expected, 1.0, 4.0 * relative_error);
}

ULTRA_TEST(pathGainPutsTheTransmitterAtItsSnr) {
    // A floor set once: each path's gain puts its transmitter at its own SNR over that floor.
    constexpr double kSigma = 0.01;
    for (const double snr_db : {-12.0, 3.0, 40.0}) {
        const double gain = pathGainForSnr(snr_db, 0.47, kSigma);
        CHECK_NEAR(noiseSigmaForSnr(snr_db, gain * 0.47), kSigma, 1e-15);
    }
}

}  // namespace ultra::sim

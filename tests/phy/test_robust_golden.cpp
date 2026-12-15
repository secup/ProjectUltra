// Golden robust frames: every robust modem's audio and its soft bits on a fixed noisy frame,
// pinned to literal values. The audio is exact: each sample is a double sum of cosines rounded
// once to float, which another platform's cosines move only where their last-place error crosses
// a float's rounding boundary (odds about 2^-29 a sample). The soft bits run through float FFTs
// and the platform's exp and log: they are pinned by sums that match within kSoftTolerance.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/splitmix64.hpp"
#include "base/units.hpp"
#include "channel.hpp"
#include "check.hpp"
#include "phy/robust.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

namespace {

// A frame's air bits, MSB-first bytes, the same for the same seed.
std::vector<std::uint8_t> airBytes(std::size_t air_bits, std::uint64_t seed) {
    std::vector<std::uint8_t> air((air_bits + 7) / 8);
    for (std::uint8_t& byte : air)
        byte = static_cast<std::uint8_t>(splitmix64Next(seed) >> 56);
    return air;
}

std::uint64_t fnv1a(std::span<const float> samples) {
    std::uint64_t hash = 0xcbf29ce484222325ULL;
    for (const float sample : samples) {
        std::uint32_t bits = 0;
        std::memcpy(&bits, &sample, sizeof bits);
        for (int byte = 0; byte < 4; ++byte) {
            hash ^= (bits >> (8U * static_cast<unsigned>(byte))) & 0xFFU;
            hash *= 0x100000001b3ULL;
        }
    }
    return hash;
}

struct Frame {
    Modulation modulation;
    std::size_t air_bits;
};

// The frames pinned: 16-FSK's DATA frame at R1/4 and R1/2, a short DBPSK control frame and the
// DQPSK DATA frame at R1/4.
constexpr Frame kFrames[] = {{.modulation = Modulation::Fsk16, .air_bits = 1920},
                             {.modulation = Modulation::Fsk16, .air_bits = 960},
                             {.modulation = Modulation::Dbpsk, .air_bits = 648},
                             {.modulation = Modulation::Dqpsk, .air_bits = 1920}};

// The soft bits' sums: their total, their magnitudes', and a weighted total whose weights change
// with the bit's place (a moved or a flipped soft bit changes it); the frame's noise and signal
// per bin and its residual CFO reading, as the reader measured them.
struct SoftPins {
    double total;
    double magnitude;
    double weighted;
    double noise_per_bin;
    double signal_per_bin;
    double residual_estimate_hz;
};

// The soft bits' rounding apart between platforms, relative to their magnitudes' sum: the float
// FFT's (about 1e-6 per bin) moved by fused multiply-adds.
constexpr double kSoftTolerance = 1e-5;

constexpr double kAmplitude = 0.002;
constexpr std::size_t kLead = 4800;
constexpr double kDialHz = 7.0;
constexpr double kCfoErrorHz = 0.6;  // the reading's error: DPSK's residual reads it

// The frame's soft bits through the robust family's reader, read at the CFO given.
FrameQuality readFrame(Modulation modulation, const test::Received& received, double cfo_hz,
                       std::span<float> llrs) {
    RobustDemodulator demodulator;
    return demodulator.demodulate({.modulation = modulation,
                                   .first = static_cast<double>(kLead) + received.delay,
                                   .cfo_hz = cfo_hz},
                                  received.analytic, llrs);
}

// A carrier of amplitude A in a 1024-sample symbol against real white noise of deviation sigma:
// Es/N0 = 256 A^2 / sigma^2.
SoftPins softPins(const Frame& frame, double es_n0_db, std::uint64_t seed) {
    const double noise_sigma = 16.0 * kAmplitude / std::sqrt(powerRatioFromDb(es_n0_db));
    std::vector<float> audio(kLead, 0.0F);
    robustModulate(frame.modulation, airBytes(frame.air_bits, seed), frame.air_bits, kAmplitude,
                   audio);
    audio.resize(audio.size() + kLead, 0.0F);
    sim::PathConfig path;
    path.dial_offset_hz = kDialHz;
    const test::Received received =
        test::throughChannel(audio, path, noise_sigma, sim::Random(seed));
    std::vector<float> llrs(frame.air_bits);
    const FrameQuality quality = readFrame(frame.modulation, received, kDialHz + kCfoErrorHz, llrs);
    SoftPins pins{.total = 0.0,
                  .magnitude = 0.0,
                  .weighted = 0.0,
                  .noise_per_bin = quality.noise_per_bin,
                  .signal_per_bin = quality.signal_per_bin,
                  .residual_estimate_hz = quality.residual_estimate_hz};
    for (std::size_t i = 0; i < llrs.size(); ++i) {
        const double llr = llrs[i];
        pins.total += llr;
        pins.magnitude += std::abs(llr);
        pins.weighted += static_cast<double>(i % 13) * llr;
    }
    return pins;
}

bool near(double actual, double expected, double scale) {
    return std::abs(actual - expected) <= kSoftTolerance * scale;
}

// Every sum within kSoftTolerance of the magnitudes' sum (the weighted one of 13 times it, its
// largest weight), each measurement within it relatively; on a mismatch, the sums as a literal.
bool matches(const SoftPins& pins, const SoftPins& expected) {
    const double scale = expected.magnitude;
    const bool same =
        near(pins.total, expected.total, scale) &&
        near(pins.magnitude, expected.magnitude, scale) &&
        near(pins.weighted, expected.weighted, 13.0 * scale) &&
        near(pins.noise_per_bin, expected.noise_per_bin, expected.noise_per_bin) &&
        near(pins.signal_per_bin, expected.signal_per_bin, expected.signal_per_bin) &&
        std::abs(pins.residual_estimate_hz - expected.residual_estimate_hz) <= kSoftTolerance;
    if (!same)
        std::printf("  {%.10g, %.10g, %.10g, %.10g, %.10g, %.10g},\n", pins.total, pins.magnitude,
                    pins.weighted, pins.noise_per_bin, pins.signal_per_bin,
                    pins.residual_estimate_hz);
    return same;
}

}  // namespace

// Each frame's audio at a unit amplitude: its length and a hash of every sample's bits.
ULTRA_TEST(theRobustAudioIsPinned) {
    constexpr std::uint64_t kHashes[] = {0x338379797a8c56d0ULL, 0x7baee6ae84048e0dULL,
                                         0x27201831fc2afd81ULL, 0x2a8a5b4eb755a9e4ULL};
    constexpr std::size_t kSamples[] = {491520, 245760, 83968, 123904};
    for (std::size_t f = 0; f < std::size(kFrames); ++f) {
        std::vector<float> audio;
        robustModulate(kFrames[f].modulation, airBytes(kFrames[f].air_bits, 8000 + f),
                       kFrames[f].air_bits, 1.0, audio);
        CHECK(audio.size() == kSamples[f] && fnv1a(audio) == kHashes[f]);
    }
}

// Each frame's soft bits near its code's floor (Es/N0 per carrier), read 0.6 Hz off the dial.
ULTRA_TEST(theRobustSoftBitsArePinned) {
    constexpr double kEsN0Db[] = {4.0, 6.0, 0.0, 3.0};
    constexpr SoftPins kPins[] = {
        {-50.46705828, 2040.98523, -315.4930735, 1.672794236, 3.888208632, 0.0},
        {-20.05595802, 1875.900771, 239.1022216, 1.054468844, 3.646253995, 0.0},
        {132.3068529, 1294.773642, 658.3656747, 4.11742288, 3.899611321, -0.8681104866},
        {-7.204105591, 4350.230133, 265.1590832, 2.114713599, 4.245893528, 0.108842102}};
    for (std::size_t f = 0; f < std::size(kFrames); ++f) {
        CHECK(matches(softPins(kFrames[f], kEsN0Db[f], 8100 + f), kPins[f]));
    }
}

}  // namespace ultra::phy

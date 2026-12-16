// Golden robust frames: every robust modem's audio and its soft bits on a fixed noisy frame,
// pinned to literal values by sums that hold within each one's rounding on any platform. The audio
// is a double sum of cosines rounded once to float a sample, and the platform's cos is not
// correctly rounded: where DPSK's carriers cancel exactly (Newman's phases at every 64th sample:
// 298 samples of the DBPSK frame, 216 of the DQPSK) the float keeps the sum's rounding residue,
// 1e-16 to 1e-15, made of the cosines' last bits (MSVC's differ from the Mac's there), so no
// sample's bits are pinned. The soft bits run through float FFTs and the platform's exp and log:
// they are pinned by sums that match within kSoftTolerance.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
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

// A frame's audio by sums: its total, its energy, and its samples each signed by a fixed
// pseudorandom sign (a tone, phase or place changed anywhere moves it by about the root of that
// symbol's energy; 16-FSK's whole tones hold their total and energy whatever they are).
struct AudioSums {
    double total;
    double energy;
    double signed_total;
};

// Each sample is a double rounded once to float, which another platform's cos moves by at most one
// float step (at most 2^-23 of the sample) where it moves it at all, or where the carriers cancel
// by the residue (1e-15): the total and the signed total then move by at most 2^-23 of the
// magnitudes' sum, the energy by 2^-22 of itself. One wrong tone moves the signed total by about
// 20, some thousand times the bound on a frame.
constexpr double kAudioTolerance = 0x1p-23;

// Whether the audio's sums are the pinned ones within kAudioTolerance; on a mismatch, the sums as a
// literal.
bool audioMatches(std::span<const float> audio, const AudioSums& expected) {
    AudioSums sums{.total = 0.0, .energy = 0.0, .signed_total = 0.0};
    double magnitude = 0.0;
    std::uint64_t signs = 0x5EED;
    for (const float sample : audio) {
        const double x = sample;
        sums.total += x;
        sums.energy += x * x;
        sums.signed_total += (splitmix64Next(signs) >> 63U) != 0 ? x : -x;
        magnitude += std::abs(x);
    }
    const double bound = kAudioTolerance * magnitude;
    const bool same =
        std::abs(sums.total - expected.total) <= bound &&
        std::abs(sums.energy - expected.energy) <= 2.0 * kAudioTolerance * sums.energy &&
        std::abs(sums.signed_total - expected.signed_total) <= bound;
    if (!same)
        std::printf("  {%.17g, %.17g, %.17g},\n", sums.total, sums.energy, sums.signed_total);
    return same;
}

struct Frame {
    Modulation modulation;
    std::size_t air_bits;
};

// The frames pinned: each robust modem's reader on a frame of its own (the spread modem's 2240 air
// bits, rung 1's DATA frame; rung 2's 1120 is the same reader on half the blocks; 16-FSK's 960,
// rung 2's DATA frame until the spread modem took it, the reader 16-FSK's control frames use; DQPSK
// R1/4, rung 3's) and a short DBPSK control frame. Rung 1 was 16-FSK R1/4 (1920) before.
constexpr Frame kFrames[] = {{.modulation = Modulation::Spread, .air_bits = 2240},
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

// The frame's soft bits through its modem's reader, read at the CFO given.
FrameQuality readFrame(Modulation modulation, const test::Received& received, double cfo_hz,
                       std::span<float> llrs) {
    return robustModem(modulation)
        .make_reader(llrs.size())
        ->read({.first = static_cast<double>(kLead) + received.delay, .cfo_hz = cfo_hz},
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

// Each frame's audio at a unit amplitude: its length, and its sums within the platforms' rounding.
ULTRA_TEST(theRobustAudioIsPinned) {
    constexpr std::size_t kSamples[] = {491520, 245760, 83968, 123904};
    constexpr AudioSums kSums[] = {{5.361666666203746e-10, 245759.99475757213, -178.46829694483759},
                                   {0.0, 122879.99961563318, 368.89754166454077},
                                   {0.0, 335871.99999376776, -696.38639949438402},
                                   {0.0, 495615.99982171954, 53.070167651845622}};
    for (std::size_t f = 0; f < std::size(kFrames); ++f) {
        std::vector<float> audio;
        robustModulate(kFrames[f].modulation, airBytes(kFrames[f].air_bits, 8000 + f),
                       kFrames[f].air_bits, 1.0, audio);
        CHECK(audio.size() == kSamples[f]);
        CHECK(audioMatches(audio, kSums[f]));
    }
}

// Each frame's soft bits near its code's floor (Es/N0 per carrier; the spread modem's per 1024
// samples at its amplitude, 2 dB: -16.1 dB channel SNR in 3 kHz, its 50 % point on AWGN), read
// 0.6 Hz off the dial. The spread read makes no choice a rounding can flip here: over 16 hearings
// with every sample moved by 1e-5, ten times the platforms' rounding, each soft sum moved by under
// 2e-6 of its scale, the noise and signal per bin by under 4e-6 of themselves, the residual by
// under 1e-7 Hz.
ULTRA_TEST(theRobustSoftBitsArePinned) {
    constexpr double kEsN0Db[] = {2.0, 6.0, 0.0, 3.0};
    constexpr SoftPins kPins[] = {
        {38.5489266, 3950.081656, -71.38082718, 2.473700395, 6.730385302, -0.6038801899},
        {-20.05595802, 1875.900771, 239.1022216, 1.054468844, 3.646253995, 0.0},
        {132.3068529, 1294.773642, 658.3656747, 4.11742288, 3.899611321, -0.8681104866},
        {-7.204105591, 4350.230133, 265.1590832, 2.114713599, 4.245893528, 0.108842102}};
    for (std::size_t f = 0; f < std::size(kFrames); ++f) {
        CHECK(matches(softPins(kFrames[f], kEsN0Db[f], 8100 + f), kPins[f]));
    }
}

}  // namespace ultra::phy

// test_noise_floor_calibration.cpp - THE receiver noise floor (INV-NOISE-FLOOR-001) against the truth.
//
// The station's in-band noise floor is the carrier sense's per-bin floors through the in-band filter
// (NoiseFloorShape::in_band_power). Each check compares it with the in-band power of the very audio
// it learned from (in_band::spanPower: the reference filter run over it), which is what the in-band
// SNR convention defines:
//   1. AWGN and the recorded real-HF noise bed, three levels, three seeds;
//   2. the AWGN dial: the reference power over the floor reads the dial;
//   3. the noise behind an SSB filter (300-2700 Hz): the floor sees the stopband too;
//   4. a receive level 40 dB down: the same reading relative to the level (INV-RX-LEVEL-001);
//   5. a 12 s broadband transmission, and 3 s bursts with 2 s gaps, at +10 dB: the floor stays at
//      the noise (the signal censored) - what the min-statistics idle estimator it replaced could
//      not do in a session (it learned only after 12 s without receive activity).

#include "audio/spectral_carrier_sense.hpp"
#include "ota_channel_core/models.hpp"
#include "sim/channel_calibration.hpp"
#include "ultra/dsp.hpp"
#include "ultra/in_band.hpp"
#include "ultra/logging.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

using ultra::audio::SpectralCarrierSense;

namespace {

int failures = 0;
int checks = 0;
#define CHECK(cond, ...)                         \
    do {                                         \
        ++checks;                                \
        std::printf((cond) ? "PASS: " : "FAIL: "); \
        std::printf(__VA_ARGS__);                \
        std::printf("\n");                       \
        if (!(cond)) ++failures;                 \
    } while (0)

constexpr double kFs = 48000.0;
constexpr size_t kChunk = 960;  // 20 ms, as the audio arrives

std::vector<float> loadRealHfLoopNoise() {
    namespace channel = ultra::ota_channel_core;
    const std::vector<std::string> candidates = {
        "recordings/ota_noise_bed_2026-05-18_20m_14100/noise_bed.wav",
        "../recordings/ota_noise_bed_2026-05-18_20m_14100/noise_bed.wav",
        "../../recordings/ota_noise_bed_2026-05-18_20m_14100/noise_bed.wav",
    };
    std::string last_error;
    for (const std::string& path : candidates) {
        try {
            return channel::loadRealHfLoopNoiseBedWav(path);
        } catch (const std::exception& e) {
            last_error = e.what();
        }
    }
    throw std::runtime_error("failed to load the real-HF noise bed: " + last_error);
}

// The channel's noise alone at `snr_db` on the dial (the simulator's in-band convention).
std::vector<float> channelNoise(bool real_hf, float snr_db, uint32_t seed,
                                const std::shared_ptr<const std::vector<float>>& bed, size_t count) {
    const std::vector<float> silence(count, 0.0f);
    if (!real_hf) {
        ultra::ota_channel_core::RngRoot root(seed);
        ultra::ota_channel_core::AWGNChannelModel model(snr_db, root.childSeed("noise-floor-awgn"));
        return model.process(silence);
    }
    ultra::ota_channel_core::RealHfLoopChannelModel model(snr_db, bed, seed);
    return model.process(silence);
}

// The floor learned from `x` fed in 20 ms chunks, and the in-band power of `from`..end of x.
struct Reading {
    bool ready = false;
    double floor = 0.0;
    double truth = 0.0;
    double errorDb() const { return 10.0 * std::log10(floor / truth); }
};
Reading learn(const std::vector<float>& x, const std::vector<float>& truth_of) {
    SpectralCarrierSense cs;
    for (size_t at = 0; at < x.size(); at += kChunk) {
        const size_t n = std::min(kChunk, x.size() - at);
        cs.observe(x.data() + at, n, at + n);
    }
    Reading r;
    const auto shape = cs.noiseFloorShape();
    r.ready = shape && shape->in_band_power > 0.0;
    r.floor = r.ready ? shape->in_band_power : 0.0;
    r.truth = ultra::in_band::spanPower(truth_of, ultra::in_band::kFillSamples).mean;
    return r;
}

// Band-limited noise (300-2700 Hz, a 401-tap FIR): an SSB receiver's passband, or a broadband
// transmission's spectrum.
std::vector<float> bandLimited(const std::vector<float>& x) {
    ultra::FIRFilter f = ultra::FIRFilter::bandpass(401, 300.0f, 2700.0f, static_cast<float>(kFs));
    std::vector<float> y(x.size());
    for (size_t i = 0; i < x.size(); ++i) y[i] = f.process(x[i]);
    return y;
}

std::vector<float> gaussian(size_t count, double sigma, uint32_t seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<double> n01(0.0, sigma);
    std::vector<float> x(count);
    for (float& v : x) v = static_cast<float>(n01(rng));
    return x;
}

}  // namespace

int main() {
    ultra::setLogLevel(ultra::LogLevel::ERROR);
    const auto bed = std::make_shared<const std::vector<float>>(loadRealHfLoopNoise());
    const size_t n = static_cast<size_t>(8.0 * kFs);  // 4.1 s of floor history, twice over

    // 1-2. The channel matrix. AWGN: the floor is a percentile of ~48 block means per bin, summed over
    // ~180 bins of the filter's support - about 1 % (0.05 dB) of spread; 0.2 dB is four of it. The
    // real bed is measured audio (hum lines, impulses): a percentile floor reads its Gaussian part,
    // the in-band power reads everything; 0.5 dB.
    for (const bool real : {false, true}) {
        double worst = 0.0;
        for (const float dial : {-6.0f, 6.0f, 18.0f}) {
            for (uint32_t seed = 1; seed <= 3; ++seed) {
                const auto x = channelNoise(real, dial, seed, bed, n);
                const Reading r = learn(x, x);
                worst = std::max(worst, std::fabs(r.errorDb()));
                std::printf("  %s dial %+5.1f seed %u: floor %.4e truth %.4e (%+.3f dB)\n",
                            real ? "real_hf" : "awgn   ", dial, seed, r.floor, r.truth, r.errorDb());
                CHECK(r.ready, "%s %+.0f dB seed %u: the floor is learned in 8 s", real ? "real_hf" : "awgn",
                      dial, seed);
                if (!real) {
                    const double read_snr =
                        10.0 * std::log10(ultra::sim::kModemReferencePower / r.floor);
                    CHECK(std::fabs(read_snr - dial) <= 0.2,
                          "awgn %+.0f dB seed %u: the reference power over the floor reads the dial "
                          "(%.2f dB)", dial, seed, read_snr);
                }
            }
        }
        const double tol = real ? 0.5 : 0.2;
        CHECK(worst <= tol, "%s: the floor reads the in-band power within %.1f dB (worst %.3f dB)",
              real ? "real_hf" : "awgn", tol, worst);
    }

    // 3. Behind an SSB filter: most of the in-band filter's support is the stopband's (low) noise.
    {
        const auto x = bandLimited(gaussian(n, 1.0, 11));
        const Reading r = learn(x, x);
        std::printf("  ssb 300-2700: floor %.4e truth %.4e (%+.3f dB)\n", r.floor, r.truth, r.errorDb());
        CHECK(r.ready && std::fabs(r.errorDb()) <= 0.2,
              "behind an SSB filter the floor reads the in-band power within 0.2 dB (%+.3f dB)", r.errorDb());
    }

    // 4. The receive level: 40 dB down reads 40 dB down, and nothing else changes.
    {
        const auto x = channelNoise(false, 6.0f, 21, bed, n);
        std::vector<float> quiet(x);
        for (float& v : quiet) v *= 0.01f;
        const Reading a = learn(x, x);
        const Reading b = learn(quiet, quiet);
        const double shift = 10.0 * std::log10(b.floor / a.floor);
        std::printf("  level: %.4e at 0 dB, %.4e at -40 dB (%+.4f dB)\n", a.floor, b.floor, shift);
        CHECK(std::fabs(shift + 40.0) < 0.01, "a 40 dB quieter input reads 40 dB lower (%+.4f dB)", shift);
    }

    // 5. A transmission: 6 s of noise, then 12 s of noise + a band-limited signal at +10 dB in-band;
    // and bursts (3 s on, 2 s off) for 20 s. The floor is compared with the noise alone.
    {
        const size_t pre = static_cast<size_t>(6.0 * kFs), on = static_cast<size_t>(12.0 * kFs);
        const auto noise = gaussian(pre + on, 0.1, 31);
        const auto sig_raw = bandLimited(gaussian(pre + on, 1.0, 32));
        const double noise_in_band = ultra::in_band::spanPower(noise, ultra::in_band::kFillSamples).mean;
        const double sig_in_band = ultra::in_band::spanPower(sig_raw, ultra::in_band::kFillSamples).mean;
        const double g = std::sqrt(10.0 * noise_in_band / sig_in_band);
        std::vector<float> x(noise);
        for (size_t i = pre; i < x.size(); ++i) x[i] += static_cast<float>(g * sig_raw[i]);
        const Reading r = learn(x, noise);
        std::printf("  through a 12 s transmission at +10 dB: floor %.4e noise %.4e (%+.3f dB)\n", r.floor,
                    r.truth, r.errorDb());
        CHECK(r.ready && std::fabs(r.errorDb()) <= 0.3,
              "through a 12 s transmission the floor stays at the noise (%+.3f dB)", r.errorDb());

        const size_t total = static_cast<size_t>(26.0 * kFs);
        const auto noise2 = gaussian(total, 0.1, 33);
        const auto sig2 = bandLimited(gaussian(total, 1.0, 34));
        std::vector<float> y(noise2);
        for (size_t i = pre; i < total; ++i) {
            const double t = static_cast<double>(i - pre) / kFs;
            if (std::fmod(t, 5.0) < 3.0) y[i] += static_cast<float>(g * sig2[i]);
        }
        const Reading b = learn(y, noise2);
        std::printf("  through 3 s bursts / 2 s gaps at +10 dB: floor %.4e noise %.4e (%+.3f dB)\n", b.floor,
                    b.truth, b.errorDb());
        CHECK(b.ready && std::fabs(b.errorDb()) <= 0.3,
              "through bursts the floor stays at the noise (%+.3f dB)", b.errorDb());
    }

    std::printf("%s: %d/%d checks\n", failures == 0 ? "PASS" : "FAIL", checks - failures, checks);
    return failures == 0 ? 0 : 1;
}

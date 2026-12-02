// INV-RX-BLANKER-001: the receive impulse blanker cuts bursts and nothing the modem sends.
#include "dsp/impulse_blanker.hpp"

#include <cmath>
#include <complex>
#include <cstdio>
#include <random>
#include <vector>

namespace {
int failures = 0;
#define CHECK(c, msg)                                   \
    do {                                                \
        if (!(c)) {                                     \
            std::printf("FAIL: %s\n", msg);             \
            ++failures;                                 \
        }                                               \
    } while (0)

constexpr double kFs = 48000.0;
constexpr double kPi = 3.14159265358979323846;

// Box-Muller from mt19937 (portable: std::normal_distribution differs across libraries).
double gaussian(std::mt19937& rng) {
    std::uniform_real_distribution<double> u(1e-12, 1.0);
    return std::sqrt(-2.0 * std::log(u(rng))) * std::cos(2.0 * kPi * u(rng));
}

}  // namespace

using ultra::dsp::ImpulseBlanker;

int main() {
    std::mt19937 rng(12345);
    {
        ImpulseBlanker b;
        std::printf("threshold %.2f x envelope, guard %zu samples\n", b.threshold(), b.guardSamples());
        CHECK(b.threshold() > 7.0 && b.threshold() < 8.5, "threshold from one false blank per hour");
    }
    {   // 1. Gaussian noise, 120 s: (essentially) never blanked.
        ImpulseBlanker b;
        std::vector<float> x(static_cast<size_t>(120 * kFs));
        for (auto& v : x) v = static_cast<float>(0.01 * gaussian(rng));
        b.process(x.data(), x.data(), x.size());
        std::printf("gaussian 120 s: %llu blanked\n", static_cast<unsigned long long>(b.blankedSamples()));
        CHECK(b.blankedSamples() <= 2 * b.guardSamples() + 1, "Gaussian noise is not blanked");
    }
    {   // 2. Gaussian + 2 ms bursts of 20 sigma every 100 ms: every burst sample zeroed, collateral
        //    only inside the guards.
        ImpulseBlanker b;
        const size_t n = static_cast<size_t>(10 * kFs), burst = static_cast<size_t>(0.002 * kFs);
        std::vector<float> x(n);
        std::vector<uint8_t> is_burst(n, 0);
        for (auto& v : x) v = static_cast<float>(0.01 * gaussian(rng));
        for (size_t s = static_cast<size_t>(0.05 * kFs); s + burst < n; s += static_cast<size_t>(0.1 * kFs)) {
            for (size_t k = 0; k < burst; ++k) {
                x[s + k] += static_cast<float>(0.2 * std::cos(2.0 * kPi * 1200.0 * k / kFs));
                if (std::abs(0.2 * std::cos(2.0 * kPi * 1200.0 * k / kFs)) > 0.12) is_burst[s + k] = 1;
            }
        }
        std::vector<float> y(n);
        b.process(x.data(), y.data(), n);
        size_t missed = 0, collateral = 0, bursts_total = 0;
        for (size_t k = 0; k < n; ++k) {
            if (is_burst[k]) { ++bursts_total; if (y[k] != 0.0f) ++missed; }
        }
        // collateral: zeroed samples farther than the guard from any burst sample
        std::vector<uint8_t> near(n, 0);
        for (size_t k = 0; k < n; ++k) {
            if (!is_burst[k]) continue;
            const size_t a = k > 200 ? k - 200 : 0, e = std::min(n, k + 201);
            for (size_t j = a; j < e; ++j) near[j] = 1;
        }
        for (size_t k = 0; k < n; ++k) if (y[k] == 0.0f && x[k] != 0.0f && !near[k]) ++collateral;
        std::printf("bursts: %zu strong burst samples, %zu missed, %zu zeroed far from a burst\n",
                    bursts_total, missed, collateral);
        CHECK(missed == 0, "every strong burst sample is blanked");
        CHECK(collateral == 0, "nothing far from a burst is blanked");
    }
    {   // 3. Silence-level noise, then a station keying up 40 dB louder: its start is kept.
        ImpulseBlanker b;
        const size_t pre = static_cast<size_t>(2 * kFs), post = static_cast<size_t>(1 * kFs);
        std::vector<float> x(pre + post);
        for (size_t k = 0; k < pre; ++k) x[k] = static_cast<float>(0.001 * gaussian(rng));
        for (size_t k = pre; k < pre + post; ++k) {
            x[k] = static_cast<float>(0.1 * std::sin(2.0 * kPi * 1000.0 * (k - pre) / kFs) +
                                      0.001 * gaussian(rng));
        }
        std::vector<float> y(x.size());
        b.process(x.data(), y.data(), x.size());
        size_t zeroed = 0;
        for (size_t k = pre; k < pre + post; ++k) if (y[k] == 0.0f) ++zeroed;
        std::printf("level step +40 dB: %zu of the new station's samples zeroed (one block = %d)\n",
                    zeroed, static_cast<int>(0.01 * kFs));
        CHECK(zeroed <= static_cast<size_t>(0.01 * kFs), "a keying station loses at most one block");
    }
    {   // 3b. A station keying up 9 dB over the noise mid-block (an 8 dB OFDM-like burst onset at a
        //     sample that is not a block boundary): its peaks are not blanked.
        ImpulseBlanker b;
        const size_t pre = static_cast<size_t>(2 * kFs) + 333, post = static_cast<size_t>(1 * kFs);
        std::vector<float> x(pre + post);
        const double clip = std::pow(10.0, 8.0 / 20.0);
        for (size_t k = 0; k < pre; ++k) x[k] = static_cast<float>(0.01 * gaussian(rng));
        for (size_t k = pre; k < pre + post; ++k) {
            double g = gaussian(rng);
            g = std::max(-clip, std::min(clip, g));
            x[k] = static_cast<float>(0.0282 * g + 0.01 * gaussian(rng));
        }
        std::vector<float> y(x.size());
        b.process(x.data(), y.data(), x.size());
        size_t zeroed = 0;
        for (size_t k = pre; k < pre + post; ++k) if (y[k] == 0.0f) ++zeroed;
        std::printf("burst onset at +9 dB mid-block: %zu samples zeroed\n", zeroed);
        CHECK(zeroed == 0, "a burst starting mid-block is not blanked");
    }
    {   // 4. A constant-envelope tone at 30 dB SNR and peak-limited OFDM-like audio (Gaussian
        //    clipped at 8 dB PAPR) at 30 dB: never blanked.
        ImpulseBlanker tone_b, ofdm_b;
        const size_t n = static_cast<size_t>(30 * kFs);
        std::vector<float> tone(n), ofdm(n);
        const double clip = std::pow(10.0, 8.0 / 20.0);
        for (size_t k = 0; k < n; ++k) {
            tone[k] = static_cast<float>(std::sin(2.0 * kPi * 1500.0 * k / kFs) + 0.0316 * gaussian(rng));
            double g = gaussian(rng);
            g = std::max(-clip, std::min(clip, g));
            ofdm[k] = static_cast<float>(g + 0.0316 * gaussian(rng));
        }
        tone_b.process(tone.data(), tone.data(), n);
        ofdm_b.process(ofdm.data(), ofdm.data(), n);
        std::printf("tone: %llu blanked, clipped OFDM-like: %llu blanked\n",
                    static_cast<unsigned long long>(tone_b.blankedSamples()),
                    static_cast<unsigned long long>(ofdm_b.blankedSamples()));
        CHECK(tone_b.blankedSamples() == 0, "a constant-envelope signal is never blanked");
        CHECK(ofdm_b.blankedSamples() == 0, "peak-limited OFDM is never blanked");
    }
    {   // 5. Digital silence passes untouched.
        ImpulseBlanker b;
        std::vector<float> z(48000, 0.0f);
        b.process(z.data(), z.data(), z.size());
        CHECK(b.blankedSamples() == 0, "digital silence is untouched");
    }
    if (failures) {
        std::printf("ImpulseBlanker: %d failure(s)\n", failures);
        return 1;
    }
    std::printf("ImpulseBlanker: PASS\n");
    return 0;
}

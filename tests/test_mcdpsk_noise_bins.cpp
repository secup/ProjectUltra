// INV-MCDPSK-NOISE-BINS-001: the MC-DPSK demodulator measures each symbol's noise in the bins between
// its carriers, and that noise - not the quiet between atmospheric crashes - is what its fading index
// subtracts and its LLRs carry.
#include "ota_channel_core/models.hpp"
#include "psk/multi_carrier_dpsk.hpp"

#include <cmath>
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

constexpr double kPi = 3.14159265358979323846;

double gaussian(std::mt19937& rng) {
    std::uniform_real_distribution<double> u(1e-12, 1.0);
    return std::sqrt(-2.0 * std::log(u(rng))) * std::cos(2.0 * kPi * u(rng));
}

struct Frame {
    ultra::Samples ref, data;
    size_t symbols = 0;
};

Frame makeFrame(const ultra::MultiCarrierDPSKConfig& cfg, size_t bytes, std::mt19937& rng) {
    ultra::MultiCarrierDPSKModulator mod(cfg);
    ultra::Bytes payload(bytes);
    for (auto& b : payload) b = static_cast<uint8_t>(rng() & 0xFF);
    Frame f;
    f.ref = mod.generateReferenceSymbol();
    f.data = mod.modulate(payload);
    f.symbols = f.data.size() / static_cast<size_t>(cfg.samples_per_symbol);
    return f;
}

double power(const ultra::Samples& x) {
    double p = 0.0;
    for (float v : x) p += static_cast<double>(v) * v;
    return p / static_cast<double>(x.size());
}

struct Result {
    bool snr_valid;
    float snr_db, mean_snr_db, fading, level_cv;
    std::vector<float> llr;
};

// Noise of per-sample variance v * level(symbol) on ref + data; the data's amplitude times gain(t).
template <class Level, class Gain>
Result run(const ultra::MultiCarrierDPSKConfig& cfg, const Frame& f, double v, Level level, Gain gain,
           std::mt19937& rng) {
    const size_t n = static_cast<size_t>(cfg.samples_per_symbol);
    ultra::Samples ref = f.ref, data = f.data;
    for (auto& x : ref) x += static_cast<float>(std::sqrt(v) * gaussian(rng));
    for (size_t i = 0; i < data.size(); ++i) {
        const double t = static_cast<double>(i) / cfg.sample_rate;
        data[i] = static_cast<float>(data[i] * gain(t) + std::sqrt(v * level(i / n)) * gaussian(rng));
    }
    ultra::MultiCarrierDPSKDemodulator demod(cfg);
    demod.setReference(ultra::SampleSpan(ref.data(), ref.size()));
    Result r;
    r.llr = demod.demodulateDataOnly(ultra::SampleSpan(data.data(), data.size()));
    r.snr_valid = demod.hasNoiseBinSNR();
    r.snr_db = demod.getNoiseBinSNRdB();
    r.mean_snr_db = demod.getNoiseBinMeanSNRdB();
    r.fading = demod.getTemporalFadingIndex();
    r.level_cv = demod.getNoiseLevelCV();
    return r;
}

}  // namespace

int main() {
    std::mt19937 rng(20261201);
    {   // 0. One in-band convention: the modem's reference FIR is the simulator's dial (2606 Hz).
        const double b = ultra::inBandNoiseBandwidthHz(48000.0);
        const double sim = ultra::ota_channel_core::kModemInBandNoisePowerFraction * 24000.0;
        std::printf("in-band noise bandwidth %.2f Hz (simulator %.2f Hz)\n", b, sim);
        CHECK(std::abs(b - sim) < 1e-3 * sim, "modem and simulator share one in-band convention");
    }
    const auto one = [](size_t) { return 1.0; };
    const auto flat = [](double) { return 1.0; };
    for (const auto& [name, cfg] : {std::pair{"DBPSK 1024", ultra::mc_dpsk_presets::robust_mid()},
                                    std::pair{"DQPSK 1024", ultra::mc_dpsk_presets::robust()},
                                    std::pair{"DBPSK 2048", ultra::mc_dpsk_presets::robust_low()}}) {
        const Frame f = makeFrame(cfg, 240, rng);
        const double ps = power(f.data);
        // In-band SNR (power through the reference FIR) -> per-sample noise variance: the FIR passes
        // B / (fs/2) of white noise, B = its noise bandwidth.
        const auto noise_var = [&](double snr_db) {
            return ps / std::pow(10.0, snr_db / 10.0) /
                   (ultra::inBandNoiseBandwidthHz(cfg.sample_rate) / (cfg.sample_rate / 2.0));
        };
        std::printf("== %s (%zu symbols)\n", name, f.symbols);

        // 1. The noise-referenced SNR on stationary Gaussian noise: the true in-band SNR.
        for (double snr : {0.0, 10.0, 20.0}) {
            double sum = 0.0;
            int n = 0;
            for (int t = 0; t < 6; ++t) {
                const Result r = run(cfg, f, noise_var(snr), one, flat, rng);
                if (r.snr_valid) {
                    sum += r.snr_db;
                    ++n;
                }
            }
            const double mean = n ? sum / n : -99.0;
            std::printf("  AWGN %4.0f dB: noise-bin SNR %.2f dB (%d/6; effective = mean on steady noise)\n",
                        snr, mean, n);
            CHECK(n == 6 && std::abs(mean - snr) < (snr >= 20.0 ? 1.0 : 0.5),
                  "noise-bin SNR reads the true in-band SNR on Gaussian noise");
        }

        // 2. A steady channel under stationary noise reads no fading.
        {
            const Result r = run(cfg, f, noise_var(0.0), one, flat, rng);
            std::printf("  steady, AWGN 0 dB: fading %.3f, noise level CV %.2f\n", r.fading, r.level_cv);
            CHECK(r.fading < 0.06, "steady channel, Gaussian noise: no fading");
            CHECK(r.level_cv < 0.5, "Gaussian noise: the per-symbol level is steady (estimation spread only)");
        }

        // 3. A steady channel under CRASHES (the noise 10x its floor in runs of 3 symbols, 1 run in 8;
        //    the same mean SNR of 0 dB) still reads no fading: the crashes are noise, not fades.
        const auto crash = [](size_t sym) { return (sym / 3) % 8 == 5 ? 10.0 : 1.0; };
        const double crash_mean = (7.0 + 10.0) / 8.0;
        {
            const Result r = run(cfg, f, noise_var(0.0) / crash_mean, crash, flat, rng);
            std::printf("  steady, crashes at 0 dB mean: fading %.3f, noise level CV %.2f; SNR mean %.2f "
                        "effective %.2f dB\n", r.fading, r.level_cv, r.mean_snr_db, r.snr_db);
            CHECK(r.fading < 0.08, "steady channel under crashes: no fading");
            CHECK(r.level_cv > 1.0, "crashes: the per-symbol noise level swings");
            // Mean SNR: the true 0 dB. Effective: 7/8 of the symbols at 2.125x the mean SNR, 1/8 at
            // 0.2125x; per cell gamma_mean = B/(nc Rs) -> 2^(7/8 log2(1+2.125 g) + 1/8 log2(1+0.2125 g)) - 1.
            const double g = ultra::inBandNoiseBandwidthHz(cfg.sample_rate) /
                             (cfg.num_carriers * cfg.getSymbolRate());
            const double ge = std::exp2(7.0 / 8.0 * std::log2(1.0 + 2.125 * g) +
                                        1.0 / 8.0 * std::log2(1.0 + 0.2125 * g)) - 1.0;
            const double expect_db = 10.0 * std::log10(ge / g);
            std::printf("    expected effective %.2f dB over the mean\n", expect_db);
            CHECK(std::abs(r.mean_snr_db) < 0.6, "crashes: the ratio of the means reads the mean SNR");
            CHECK(std::abs((r.snr_db - r.mean_snr_db) - expect_db) < 0.6,
                  "crashes: the effective SNR credits the quiet between them, as derived");
        }

        // 4. A real slow fade (power 1 + 0.8 sin, 0.3 Hz) at 10 dB: amplitude CV = power CV / 2 =
        //    0.8 / sqrt(2) / 2 = 0.283.
        {
            const auto fade = [](double t) { return std::sqrt(1.0 + 0.8 * std::sin(2.0 * kPi * 0.3 * t)); };
            double sum = 0.0;
            for (int t = 0; t < 4; ++t) sum += run(cfg, f, noise_var(10.0), one, fade, rng).fading;
            std::printf("  slow fade (true 0.283) at 10 dB: fading %.3f\n", sum / 4.0);
            CHECK(std::abs(sum / 4.0 - 0.283) < 0.07, "a real fade reads its depth");
        }

        // 5. The LLRs inside a crash carry less confidence than between crashes.
        {
            const Result r = run(cfg, f, noise_var(5.0) / crash_mean, crash, flat, rng);
            const size_t per_sym = static_cast<size_t>(cfg.num_carriers * cfg.bits_per_symbol);
            double in_sum = 0.0, out_sum = 0.0;
            size_t in_n = 0, out_n = 0;
            for (size_t s = 1; s + 1 < f.symbols; ++s) {
                const bool in = crash(s) > 1.0 || crash(s - 1) > 1.0;
                for (size_t b = 0; b < per_sym; ++b) {
                    const double a = std::abs(r.llr[s * per_sym + b]);
                    (in ? in_sum : out_sum) += a;
                    ++(in ? in_n : out_n);
                }
            }
            const double ratio = (in_sum / in_n) / (out_sum / out_n);
            std::printf("  crash LLR magnitude / clean: %.2f\n", ratio);
            CHECK(ratio < 0.5, "a crash's symbols are de-weighted");
        }
    }

    // 6. A geometry without room between its carriers (512 samples per symbol: carriers 3.05 bins
    //    apart) has no noise bins and keeps the former estimators.
    {
        ultra::MultiCarrierDPSKConfig cfg;  // 8 carriers, 512 samples per symbol
        const Frame f = makeFrame(cfg, 120, rng);
        const Result r = run(cfg, f, 1e-4, one, flat, rng);
        CHECK(!r.snr_valid, "no noise bins when the carriers leave no room");
    }

    if (failures) {
        std::printf("McDpskNoiseBins: %d failure(s)\n", failures);
        return 1;
    }
    std::printf("McDpskNoiseBins: PASS\n");
    return 0;
}

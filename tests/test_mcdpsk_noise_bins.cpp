// INV-MCDPSK-NOISE-BINS-001: the MC-DPSK demodulator measures each symbol's noise in the bins between
// its carriers, and that noise - not the quiet between atmospheric crashes - is what its fading index
// subtracts and its LLRs carry.
// INV-MCDPSK-CARRIER-LLR-001: each carrier's LLRs carry its own phase noise - a carrier the receive
// filter removed no longer decides with the clean carriers' confidence, and a flat channel keeps one
// scale.
// INV-MFSK-TONE-LLR-001: each 16-FSK tone's metric carries its own noise and signal levels - a tone
// the receive filter or the transmitter removed is no longer excluded when it was sent.
#include "ultra/in_band.hpp"
#include "ota_channel_core/models.hpp"
#include "psk/multi_carrier_dpsk.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <span>
#include <cstdio>
#include <cstdlib>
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
    std::vector<float> factors;
    std::vector<double> tone_g, tone_a2;  // 16-FSK: each tone's levels (empty: the frame's)
    double s2 = 0.0, a2 = 0.0;
};

void keepToneLevels(const ultra::MultiCarrierDPSKDemodulator& demod, Result& r) {
    const auto& o = demod.lastMfskObservation();
    r.tone_g = o.tone_g;
    r.tone_a2 = o.tone_a2;
    r.s2 = o.s2;
    r.a2 = o.a2;
}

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
    r.factors = demod.lastCarrierFactors();
    keepToneLevels(demod, r);
    return r;
}


// The same frame heard through the receiving radio's IF filter (OTASim's RxBandpassChannelModel, the
// gate's --rx-filter), the noise added ahead of it as on the air. Noise runs before and after the
// frame so the filter is in its steady state; its group delay is removed. tx_cut: the filter is the
// TRANSMITTER's (it cuts the signal only) and the noise joins after it.
Result runFiltered(const ultra::MultiCarrierDPSKConfig& cfg, const Frame& f, double v, float lo, float hi,
                   std::mt19937& rng, bool tx_cut = false) {
    using ultra::ota_channel_core::RxBandpassChannelModel;
    const size_t d = (RxBandpassChannelModel::kTaps - 1) / 2;
    std::vector<float> x(d + f.ref.size() + f.data.size() + d, 0.0f);
    std::copy(f.ref.begin(), f.ref.end(), x.begin() + static_cast<std::ptrdiff_t>(d));
    std::copy(f.data.begin(), f.data.end(), x.begin() + static_cast<std::ptrdiff_t>(d + f.ref.size()));
    if (!tx_cut) {
        for (auto& s : x) s += static_cast<float>(std::sqrt(v) * gaussian(rng));
    }
    RxBandpassChannelModel filt(std::make_unique<ultra::ota_channel_core::PassthroughChannelModel>(), lo, hi,
                                static_cast<uint32_t>(cfg.sample_rate));
    std::vector<float> y = filt.process(std::span<const float>(x.data(), x.size()));
    if (tx_cut) {
        for (auto& s : y) s += static_cast<float>(std::sqrt(v) * gaussian(rng));
    }
    const auto at = y.begin() + static_cast<std::ptrdiff_t>(2 * d);
    ultra::Samples ref(at, at + static_cast<std::ptrdiff_t>(f.ref.size()));
    ultra::Samples data(at + static_cast<std::ptrdiff_t>(f.ref.size()),
                        at + static_cast<std::ptrdiff_t>(f.ref.size() + f.data.size()));
    ultra::MultiCarrierDPSKDemodulator demod(cfg);
    demod.setReference(ultra::SampleSpan(ref.data(), ref.size()));
    Result r;
    r.llr = demod.demodulateDataOnly(ultra::SampleSpan(data.data(), data.size()));
    r.factors = demod.lastCarrierFactors();
    keepToneLevels(demod, r);
    return r;
}

// The LLRs' mutual information with the sent bits (the EXIT-chart estimate, bits per coded bit): 1 for
// a certain decoder input, 0 for none, below 0 when the LLRs are confidently wrong. The sent bits are
// the signs a noiseless frame demodulates to.
double llrMutualInformation(const std::vector<float>& llr, const std::vector<float>& sent) {
    double sum = 0.0;
    size_t n = 0;
    for (size_t j = 0; j < llr.size() && j < sent.size(); ++j) {
        const double t = (sent[j] >= 0.0f ? 1.0 : -1.0) * llr[j];
        sum += (std::max(-t, 0.0) + std::log1p(std::exp(-std::abs(t)))) / std::log(2.0);
        ++n;
    }
    return n ? 1.0 - sum / static_cast<double>(n) : 0.0;
}

}  // namespace

int main() {
    std::mt19937 rng(20261201);
    {   // 0. One in-band convention: the simulator's dial leaves its SNR in the modem's B (2606 Hz).
        const double b = ultra::in_band::noiseBandwidthHz(48000.0);
        const double sigma = ultra::ota_channel_core::modemReferenceNoiseStddev(10.0f);
        const double in_band_snr_db =
            10.0 * std::log10(ultra::ota_channel_core::kModemReferencePower /
                              (sigma * sigma * b / 24000.0));
        std::printf("in-band noise bandwidth %.2f Hz; a 10 dB dial reads %.4f dB in it\n", b,
                    in_band_snr_db);
        CHECK(std::abs(in_band_snr_db - 10.0) < 1e-3, "modem and simulator share one in-band convention");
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
                   (ultra::in_band::noiseBandwidthHz(cfg.sample_rate) / (cfg.sample_rate / 2.0));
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
            const double g = ultra::in_band::noiseBandwidthHz(cfg.sample_rate) /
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

        // 7. Through a 300-1800 Hz IF filter (a 1.5 kHz SSB filter; the carriers run 500-2500 Hz) at
        //    20 dB the carriers above the filter carry only their neighbours' leakage. Their LLRs
        //    follow the frame law on their own phase noise, 2 / sigma_c, with sigma_c^2 the decided
        //    error's variance of a uniform phase: pi^2/12 DBPSK (scale 2.2), pi^2/48 DQPSK (4.4; its
        //    decision region bounds the error at pi/4) against the passed carriers' cap of 20 - under
        //    a quarter of their magnitude. With one scale (the frame's, ~3.6 DBPSK / ~6.9 DQPSK here)
        //    the removed carriers decided at random with the passed ones' confidence: the LLRs'
        //    mutual information ~0.30 DBPSK and ~-0.2 DQPSK (derived); per carrier ~0.5 and ~0.1
        //    (DQPSK draw to draw 0.08-0.15: three random carriers set it).
        //    DBPSK (the CONNECT) then carries well over the 0.25 an R1/4 code needs. A flat channel
        //    (Gaussian noise, no filter) keeps one scale: every factor within the carriers'
        //    estimation spread of 1. Its own generator: the cases above draw what they drew before.
        {
            std::mt19937 rng7(20261209);
            const Result clean = run(cfg, f, noise_var(80.0), one, flat, rng7);
            const Result r = runFiltered(cfg, f, noise_var(20.0), 300.0f, 1800.0f, rng7);
            const std::vector<float> fc = cfg.getCarrierFreqs();
            const size_t nc = fc.size(), bps = static_cast<size_t>(cfg.bits_per_symbol);
            double pass_mag = 0.0, cut_mag = 0.0, pass_n = 0.0, cut_n = 0.0;
            float pass_min_fac = 1e9f, cut_max_fac = 0.0f;
            for (size_t c = 0; c < nc; ++c) {
                const bool cut = fc[c] > 1800.0f + 100.0f, pass = fc[c] < 1800.0f - 100.0f;
                if (!cut && !pass) continue;  // inside the filter's transition band
                double mag = 0.0, n = 0.0;
                for (size_t i = c * bps; i < r.llr.size(); i += nc * bps) {
                    for (size_t b = 0; b < bps; ++b) {
                        mag += std::abs(r.llr[i + b]);
                        n += 1.0;
                    }
                }
                (cut ? cut_mag : pass_mag) += mag;
                (cut ? cut_n : pass_n) += n;
                const float fac = c < r.factors.size() ? r.factors[c] : 1.0f;
                if (cut) cut_max_fac = std::max(cut_max_fac, fac);
                else pass_min_fac = std::min(pass_min_fac, fac);
            }
            const double ratio = (cut_mag / std::max(cut_n, 1.0)) / (pass_mag / std::max(pass_n, 1.0));
            const double mi = llrMutualInformation(r.llr, clean.llr);
            std::printf("  300-1800 Hz filter, 20 dB: cut / passed LLR magnitude %.3f, factors cut <= %.2f "
                        "passed >= %.2f, LLR mutual information %.3f\n", ratio, cut_max_fac, pass_min_fac, mi);
            CHECK(r.factors.size() == nc, "the per-carrier factors are published");
            CHECK(ratio < 0.25, "a carrier the filter removed decides with little confidence");
            CHECK(cut_max_fac < pass_min_fac, "every removed carrier weighs less than every passed one");
            CHECK(mi > (cfg.bits_per_symbol == 2 ? 0.0 : 0.4),
                  "the filtered frame's LLRs carry information (DBPSK: over an R1/4 code's need)");
            for (double snr : {0.0, 10.0}) {
                float dev = 0.0f;
                for (int t = 0; t < 4; ++t) {
                    const Result a = run(cfg, f, noise_var(snr), one, flat, rng7);
                    for (float x : a.factors) dev = std::max(dev, std::abs(x - 1.0f));
                }
                std::printf("  flat AWGN %4.0f dB: largest carrier factor deviation from 1: %.3f\n", snr, dev);
                CHECK(dev < 0.15f, "a flat channel keeps one LLR scale");
            }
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

    // 8. 16-FSK (INV-MFSK-TONE-LLR-001): the 16 tones run 500-2500 Hz; a 300-1800 Hz filter removes
    //    the top 6. Each symbol sends one tone; with the frame's one noise and one signal level a
    //    removed tone - near-silent - scored about -a2/s2, so a symbol that sent it (6 in 16) was
    //    decided among the passed tones with confidence: the LLRs' mutual information near or below
    //    zero. With each tone's own levels a removed tone carries what is left of it: through the
    //    RECEIVER's filter (signal and noise cut alike) up to its full SNR; through the TRANSMITTER's
    //    (the noise stays) nothing - an erasure, the symbol then one of the 6 removed tones, so its
    //    4 bits keep 4 - log2 6 = 1.42 and the frame (10 x 4 + 6 x 1.42) / 64 = 0.76 of a bit per
    //    coded bit, over the 0.5 the handshake's R1/2 code needs. A flat channel keeps the frame's
    //    levels: every tone within its estimation spread of them.
    {
        std::mt19937 rng8(20261210);
        ultra::MultiCarrierDPSKConfig cfg = ultra::mc_dpsk_presets::level8();
        cfg.samples_per_symbol = 1024;
        cfg.mfsk_tones = 16;
        const Frame f = makeFrame(cfg, 120, rng8);
        const double ps = power(f.data);
        const auto noise_var = [&](double snr_db) {
            return ps / std::pow(10.0, snr_db / 10.0) /
                   (ultra::in_band::noiseBandwidthHz(cfg.sample_rate) / (cfg.sample_rate / 2.0));
        };
        std::printf("== 16-FSK (%zu symbols)\n", f.symbols);
        const Result clean = run(cfg, f, noise_var(80.0), one, flat, rng8);
        const std::vector<float> tones = cfg.getMfskToneFreqs();
        if (const char* e = std::getenv("NB_MFSK_SWEEP")) {
            (void)e;
            for (double snr : {-5.0, 0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0}) {
                double mi_sum = 0.0;
                for (int t = 0; t < 4; ++t) {
                    const Result r = runFiltered(cfg, f, noise_var(snr), 300.0f, 1800.0f, rng8, false);
                    mi_sum += llrMutualInformation(r.llr, clean.llr);
                }
                std::printf("    sweep %5.1f dB: MI %.3f\n", snr, mi_sum / 4.0);
            }
        }
        for (bool tx_cut : {false, true}) {
            const Result r = runFiltered(cfg, f, noise_var(20.0), 300.0f, 1800.0f, rng8, tx_cut);
            const double mi = llrMutualInformation(r.llr, clean.llr);
            double pass_snr = 0.0, cut_snr = 0.0;
            int pass_n = 0, cut_n = 0;
            for (size_t m = 0; m < tones.size() && m < r.tone_g.size() && m < r.tone_a2.size(); ++m) {
                const double snr = r.tone_a2[m] / (r.s2 * r.tone_g[m]);
                if (tones[m] < 1700.0f) { pass_snr += snr; ++pass_n; }
                if (tones[m] > 1900.0f) { cut_snr += snr; ++cut_n; }
            }
            if (std::getenv("NB_DEBUG")) {
                for (size_t m = 0; m < tones.size() && m < r.tone_g.size() && m < r.tone_a2.size(); ++m)
                    std::printf("    tone %2zu %6.0f Hz: g %.3g a2/frame %.3g snr %.1f dB\n", m, tones[m],
                                r.tone_g[m], r.tone_a2[m] / r.a2,
                                10.0 * std::log10(r.tone_a2[m] / (r.s2 * r.tone_g[m])));
                std::printf("    s2 %.3g a2 %.3g\n", r.s2, r.a2);
                int agree = 0, n = 0;
                for (size_t j = 0; j < r.llr.size() && j < clean.llr.size(); ++j, ++n)
                    agree += (r.llr[j] >= 0) == (clean.llr[j] >= 0);
                std::printf("    hard bits agree %d / %d\n", agree, n);
            }
            pass_snr /= std::max(pass_n, 1);
            cut_snr /= std::max(cut_n, 1);
            std::printf("  300-1800 Hz %s filter, 20 dB: tone SNR passed %.1f dB, removed %.1f dB; LLR "
                        "mutual information %.3f\n", tx_cut ? "transmitter" : "receiver",
                        10.0 * std::log10(std::max(pass_snr, 1e-9)), 10.0 * std::log10(std::max(cut_snr, 1e-9)), mi);
            CHECK(r.tone_g.size() == tones.size() && r.tone_a2.size() == tones.size(),
                  "16-FSK: each tone's levels are published");
            CHECK(mi > 0.6, "16-FSK through a filter: the LLRs carry over the R1/2 code's need");
            if (tx_cut) {
                CHECK(cut_snr < 0.1 * pass_snr, "a tone the transmitter cut reads (nearly) no signal");
            }
        }
        //    At -5 dB (the floor's region) the tones' noise is the channel's: one level, each tone's
        //    estimate within its own spread (the median of ~225 exponential cells: relative standard
        //    deviation 1 / (ln 2 sqrt 225) = 0.096; a frame's largest of 16 is ~2.2 of them, the
        //    shrinkage takes most of it out). At 10 dB the neighbours' leakage (-25.6 dB at one tone,
        //    falling as 1/k) is a large part of the cells, and a middle tone has more neighbours than
        //    an edge tone: a real spread, measured as one.
        for (double snr : {-5.0, 10.0}) {
            double dev_g = 0.0, dev_a = 0.0;
            for (int t = 0; t < 4; ++t) {
                const Result a = run(cfg, f, noise_var(snr), one, flat, rng8);
                double mg = 0.0, ma = 0.0;
                for (double x : a.tone_g) mg += x / static_cast<double>(a.tone_g.size());
                for (double x : a.tone_a2) ma += x / static_cast<double>(a.tone_a2.size());
                for (double x : a.tone_g) dev_g = std::max(dev_g, std::abs(x / mg - 1.0));
                for (double x : a.tone_a2) dev_a = std::max(dev_a, std::abs(x / ma - 1.0));
                if (std::getenv("NB_DEBUG") && t == 0) {
                    for (size_t m = 0; m < a.tone_g.size(); ++m) std::printf(" %.2f", a.tone_g[m] / mg);
                    std::printf("\n");
                }
            }
            std::printf("  flat AWGN %3.0f dB: largest tone noise deviation %.3f, signal deviation %.3f\n",
                        snr, dev_g, dev_a);
            CHECK(dev_g < (snr < 0.0 ? 0.22 : 0.3) && dev_a < 0.1,
                  "16-FSK on a flat channel: one signal level; one noise level at the floor");
        }
    }

    if (failures) {
        std::printf("McDpskNoiseBins: %d failure(s)\n", failures);
        return 1;
    }
    std::printf("McDpskNoiseBins: PASS\n");
    return 0;
}

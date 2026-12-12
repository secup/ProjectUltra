// INV-OFDM-LTS-CREST-001 / INV-TX-LTS-UNCLIPPED-001: the OFDM LTS is the same reference at every rung.
//   1. Its cells (lts_sequence.hpp) are unit-modulus on every logical carrier, pilot positions
//      included, and the modulator's real output has the designed envelope crest per symbol body
//      (~1.3 dB) on both production geometries, ~1.5 / ~2.4 dB with the symbol boundary - it was
//      7.7 dB wideband / 5.1 dB at 500 Hz with the pilots in it.
//   2. Through peak control at every headroom the production rungs use (h = 0 .. 6 dB), with the
//      LTS pair declared unclipped: the pair leaves the clip as the modulator made it (the same
//      waveform at every h, at the clipped data's gain) and an exact repeat, and the burst's peak is
//      never in it (the clipped data's crest stays above the LTS's) - leaving it unclipped costs no
//      transmit power.
//   3. Undeclared, the clip distorts it the more the lower h (the bug this fixes: the reference
//      changed shape with the rung).

#include "ultra/dsp.hpp"
#include "ultra/ofdm.hpp"
#include "ultra/peak_control.hpp"
#include "ultra/types.hpp"
#include "ofdm/lts_sequence.hpp"
#include "ofdm/pilot_pattern.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <random>
#include <vector>

using namespace ultra;

namespace {
int g_fail = 0;
void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what);
    if (!ok) ++g_fail;
}

// |analytic(x)|^2 by FFT over a power-of-two padded copy (edges excluded by the callers).
std::vector<double> envelope2(const Samples& x) {
    size_t n = 1;
    while (n < 2 * x.size()) n <<= 1;
    FFT fft(n);
    std::vector<Complex> a(n, Complex(0, 0)), f(n);
    for (size_t i = 0; i < x.size(); ++i) a[i] = Complex(x[i], 0.0f);
    fft.forward(a, f);
    for (size_t k = 1; k < n / 2; ++k) f[k] *= 2.0f;
    for (size_t k = n / 2 + 1; k < n; ++k) f[k] = Complex(0, 0);
    fft.inverse(f, a);
    std::vector<double> e(x.size());
    for (size_t i = 0; i < x.size(); ++i) e[i] = std::norm(a[i]) * static_cast<double>(n) * n;  // scale-free use
    return e;
}

double crestDb(const std::vector<double>& e, size_t b, size_t end) {
    double s = 0, pk = 0;
    for (size_t i = b; i < end; ++i) {
        s += e[i];
        pk = std::max(pk, e[i]);
    }
    return 10.0 * std::log10(pk / (s / static_cast<double>(end - b)));
}
}  // namespace

int main() {
    char m[256];
    // 1. The cells and the modulator's crest.
    for (size_t nc : {size_t{59}, size_t{21}, size_t{30}}) {
        const auto cells = ofdm_pilots::ltsCells(nc);
        bool unit = cells.size() == nc;
        for (const auto& c : cells) unit = unit && std::abs(std::abs(c) - 1.0f) < 1e-6f;
        std::snprintf(m, sizeof(m), "%zu carriers: %zu unit-modulus cells", nc, cells.size());
        check(unit, m);
    }
    struct Geo {
        const char* name;
        ModemConfig cfg;
    };
    const Geo geos[] = {{"wideband", presets::balanced()}, {"500 Hz", presets::narrowbandOFDM()}};
    for (const auto& g0 : geos) {
        ModemConfig cfg = g0.cfg;
        cfg.use_pilots = true;  // the coherent sessions' configuration
        OFDMModulator mod(cfg);
        const Samples lts = mod.generateTrainingSymbols(2);
        std::mt19937 rng(7);
        std::vector<uint8_t> bytes(3000);
        for (auto& b : bytes) b = static_cast<uint8_t>(rng() & 0xff);
        const Samples data = mod.modulate(ByteSpan(bytes.data(), bytes.size()), Modulation::QPSK);
        const size_t sym = cfg.getSymbolDuration();
        check(lts.size() == 2 * sym, "two LTS symbols");
        // The LTS alone, cyclically extended so the envelope has no edge: symbol 2 then symbol 1.
        Samples ext(lts.begin() + sym, lts.end());
        ext.insert(ext.end(), lts.begin(), lts.end());
        ext.insert(ext.end(), lts.begin(), lts.begin() + sym);
        const auto e = envelope2(ext);
        const double c = crestDb(e, sym, 3 * sym);
        // A symbol body alone, cyclically: the designed crest (the pair adds the symbol boundary).
        Samples body_ext;
        const size_t cp = cfg.getCyclicPrefix();
        for (int r = 0; r < 4; ++r) body_ext.insert(body_ext.end(), lts.begin() + cp, lts.begin() + sym);
        const auto eb = envelope2(body_ext);
        const double cb = crestDb(eb, sym - cp, 3 * (sym - cp));
        std::snprintf(m, sizeof(m), "%s: LTS envelope crest %.2f dB per symbol body (designed ~1.3), %.2f dB with the CP boundary (was 7.7 / 5.1 with the pilots in it)",
                      g0.name, cb, c);
        check(cb <= 1.5 && c <= 2.6, m);

        // 2/3. A burst: silence, LTS pair, data, silence; clipped at every production headroom.
        Samples burst(4800, 0.0f);
        const size_t lts_at = burst.size();
        burst.insert(burst.end(), lts.begin(), lts.end());
        burst.insert(burst.end(), data.begin(), data.end());
        burst.insert(burst.end(), 4800, 0.0f);
        const size_t data_at = lts_at + lts.size(), data_end = data_at + data.size();
        const float df = static_cast<float>(cfg.sample_rate) / static_cast<float>(cfg.fft_size);
        // The production clip's band (ModemEngine::applyOfdmPeakControl): the carriers +- 3 bins.
        const float lo = ofdm_pilots::carrierFrequencyHzForLogical(cfg, 0) - 3.0f * df;
        const float hi = ofdm_pilots::carrierFrequencyHzForLogical(cfg, cfg.num_carriers - 1) + 3.0f * df;
        bool all_same = true;
        for (float h : {0.0f, 1.0f, 2.0f, 3.0f, 4.0f, 6.0f}) {
            Samples kept = burst, plain = burst;
            const std::vector<peak_control::SampleRange> spans = {{lts_at, lts_at + lts.size()}};
            peak_control::apply(kept, h, static_cast<float>(cfg.sample_rate), lo, hi, {}, spans);
            peak_control::apply(plain, h, static_cast<float>(cfg.sample_rate), lo, hi);
            // A span's gain through the clip: its output's correlation with its input over the input's
            // power (for the clipped data, the Bussgang gain - its distortion is uncorrelated). The
            // data against its band-limited input (the clip's band limit takes the raw symbols' own
            // splatter off, 1-2 % of their energy), the LTS against its raw input (it leaves as is).
            Samples banded = burst;
            peak_control::apply(banded, 60.0f, static_cast<float>(cfg.sample_rate), lo, hi);  // no clip
            auto gainOf = [&](const Samples& y, size_t from, size_t to) {
                const Samples& in = from >= data_at ? banded : burst;
                double xy = 0, xx = 0;
                for (size_t i = from; i < to; ++i) {
                    xy += double(in[i]) * y[i];
                    xx += double(in[i]) * in[i];
                }
                return xy / std::max(xx, 1e-30);
            };
            // Against the modulator's LTS up to its level (the clipped data's gain).
            auto sdrVsInput = [&](const Samples& y) {
                const double k = gainOf(y, lts_at, data_at);
                double s = 0, d = 0;
                for (size_t i = 0; i < lts.size(); ++i) {
                    s += k * k * double(lts[i]) * lts[i];
                    d += (double(y[lts_at + i]) - k * lts[i]) * (double(y[lts_at + i]) - k * lts[i]);
                }
                return 10.0 * std::log10(s / std::max(d, 1e-30));
            };
            double pair = 0, pd = 0;
            for (size_t i = 0; i < sym; ++i) {
                pair += double(kept[lts_at + i]) * kept[lts_at + i];
                const double dd = double(kept[lts_at + i]) - kept[lts_at + sym + i];
                pd += dd * dd;
            }
            const auto ek = envelope2(kept);
            double pk_lts = 0, pk_data = 0;
            for (size_t i = lts_at; i < data_at; ++i) pk_lts = std::max(pk_lts, ek[i]);
            for (size_t i = data_at; i < data_end; ++i) pk_data = std::max(pk_data, ek[i]);
            std::snprintf(m, sizeof(m),
                          "%s h=%.0f: LTS vs modulator %.1f dB (undeclared: %.1f dB), pair %.1f dB, LTS peak %.2f dB under the data's",
                          g0.name, h, sdrVsInput(kept), sdrVsInput(plain), 10.0 * std::log10(pair / std::max(pd, 1e-30)),
                          10.0 * std::log10(pk_data / pk_lts));
            check(sdrVsInput(kept) > 40.0 && 10.0 * std::log10(pair / std::max(pd, 1e-30)) > 60.0 && pk_lts < pk_data, m);
            if (h == 0.0f) {
                // (The old 7.7 dB-crest LTS left an h = 0 clip at 11.7 dB; even this one is touched.)
                std::snprintf(m, sizeof(m), "%s h=0: undeclared, the clip distorts the LTS (%.1f dB)", g0.name,
                              sdrVsInput(plain));
                check(sdrVsInput(plain) < 35.0, m);
            }
            // The same waveform at every headroom (up to its level): its fit to the modulator's.
            all_same = all_same && sdrVsInput(kept) > 60.0;
            // Its gain against the clipped data's: the same (the pilots' scale; the receiver's channel
            // estimate from the LTS seeds the pilots' Wiener history).
            const double k_lts = gainOf(kept, lts_at, data_at), k_data = gainOf(kept, data_at, data_end);
            const double gain_db = 20.0 * std::log10(k_lts / k_data);
            std::snprintf(m, sizeof(m), "%s h=%.0f: LTS gain %+.3f dB against the clipped data's (data %.2f dB)", g0.name,
                          h, gain_db, 20.0 * std::log10(k_data));
            check(std::abs(gain_db) < 0.05, m);
        }
        std::snprintf(m, sizeof(m), "%s: the LTS leaves the clip the same at every headroom", g0.name);
        check(all_same, m);
    }
    std::printf("%s\n", g_fail ? "FAILED" : "ALL PASSED");
    return g_fail ? 1 : 0;
}

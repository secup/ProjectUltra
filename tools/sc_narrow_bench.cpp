// sc_narrow_bench - a single-carrier 500 Hz PHY prototype, measured on the project's own channels.
//
// Question: is a single-carrier waveform the better 500 Hz design than narrowband OFDM? From first
// principles it should be: a 500 Hz HF channel fades FLAT (coherence bandwidth ~1-2 kHz), so OFDM's
// frequency diversity does not exist there, while its costs do - a peak-to-average ratio a
// peak-limited radio pays in average power, a 4 ms cyclic prefix on 42.7 ms symbols, and long
// symbols that a Moderate channel changes under. A single carrier at ~400 baud keeps the low
// peak-to-average ratio and lets an adaptive equalizer follow the channel every 2.5 ms.
//
// This bench measures it with everything else equal to OFDM_NARROW's data frames:
//   - the same turbo code (fec/turbo_codec) and the same 2592 air bits per frame;
//   - the same channel models (ota_channel_core: AWGN / ITU-R F.1520 Good / Moderate), the same
//     noise convention (fixed modem reference, independent of the signal), a 7.3 Hz dial offset,
//     and the receiving radio's 500 Hz IF filter (1250-1750 Hz);
//   - the same peak-limited transmitter: every frame normalized to the hardware TX peak
//     (normalizeTxBurstForHardware), so the SNR axis is the GUI gate's --snr-db.
//
// Waveform: root-raised-cosine single carrier at 1500 Hz (alpha 0.2: 480 Hz occupied), 400 baud.
// Frame: preamble (two copies of a 63-symbol m-sequence: timing, fine CFO, equalizer training),
// then blocks of [unique word, UW_LEN known symbols][data, BLOCK_DATA symbols], and a closing UW.
// Receiver: matched filter, preamble timing and CFO, a T/2-spaced RLS decision-feedback equalizer
// trained on every known symbol and decision-directed in between, a second-order decision-directed
// phase tracker, max-log soft demapping against the equalizer's measured error variance, turbo.
//
//   sc_narrow_bench --mod 16apsk --rate r3_4 --channel good --snr 10 --frames 40
//   sc_narrow_bench --sweep --mod 8psk --rate r2_3 --channel moderate --snr-from 4 --snr-to 20
//
// Prints FER, the frame's on-air time, the PHY goodput at that FER and the TX peak-to-average ratio.

#include "fec/turbo_codec.hpp"
#include "ota_channel_core/models.hpp"
#include "ota_channel_core/rng.hpp"
#include "ultra/tx_burst_normalization.hpp"

#include <algorithm>
#include <bit>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <numeric>
#include <random>
#include <string>
#include <vector>

namespace {

using cf = std::complex<float>;
using cd = std::complex<double>;
namespace occ = ultra::ota_channel_core;

constexpr double kPi = 3.14159265358979323846;
constexpr int kFs = 48000;

struct Params {
    std::string mod = "qpsk";
    std::string rate = "r3_4";
    std::string channel = "awgn";
    float snr_db = 10.0f;
    int frames = 30;
    uint64_t seed = 1;
    bool sweep = false;
    float snr_from = 0.0f, snr_to = 20.0f, snr_step = 2.0f;
    int baud = 400;
    float alpha = 0.2f;
    float fc = 1500.0f;
    float cfo_hz = 7.3f;
    float cfo_prior_err_hz = 0.5f;  // the session's CFO knowledge (handshake chirp) is this far off
    int uw_len = 16;
    int block_data = 112;
    int air_bits = 2592;            // = an OFDM_NARROW data frame (4 x 648)
    float tx_peak = ultra::sim::kHardwareTxDefaultPeakTarget;
    bool rx_filter = true;
    float rls_lambda = 0.99f;
    int nff = 12;                   // feedforward taps, T/2 spaced
    int nfb = 4;                    // feedback taps, T spaced
    bool verbose = false;
    bool pll = false;               // a DD phase loop ahead of the RLS (off: the RLS tracks phase)
    double q = 0.0;                 // random-walk process noise added to P's diagonal per symbol
    bool genie = false;             // feed back the true data symbols (bounds error propagation's cost)
    bool noise_llr = true;          // per-symbol LLR variance from the measured noise x the FF taps' gain
    int passes = 1;                 // equalizer passes; >1 feeds the decoder's posterior back
    bool uw_anchor = true;          // LS complex-gain re-anchor of the equalizer on each unique word
    bool nis_reset = true;          // widen P when a known symbol's innovation fails the chi-square test
};

// ----------------------------------------------------------------------------- constellations

struct Constellation {
    std::string name;
    int bits = 0;
    std::vector<cf> pts;    // indexed by label
};

// Binary switching: assign labels to points so near neighbours differ in few bits (the BICM
// labelling cost, a union bound at an operating SNR). Deterministic.
std::vector<cf> bsaLabel(const std::vector<cf>& pts_in, int bits, double sigma2) {
    const int M = static_cast<int>(pts_in.size());
    std::vector<int> label_of(M);
    std::iota(label_of.begin(), label_of.end(), 0);
    auto cost = [&](const std::vector<int>& lab) {
        double c = 0.0;
        for (int i = 0; i < M; ++i) {
            for (int j = i + 1; j < M; ++j) {
                const double d2 = std::norm(cd(pts_in[i]) - cd(pts_in[j]));
                c += std::popcount(static_cast<unsigned>(static_cast<unsigned>(lab[i] ^ lab[j]))) *
                     std::exp(-d2 / (4.0 * sigma2));
            }
        }
        return c;
    };
    std::vector<int> best = label_of;
    double best_c = cost(best);
    uint64_t state = 0x9E3779B97F4A7C15ull;
    for (int restart = 0; restart < 12; ++restart) {
        std::vector<int> lab = best;
        if (restart > 0) {
            for (int k = 0; k < M; ++k) {
                const int j = static_cast<int>(ultra::fec::turbo::splitmix64Next(state) % M);
                std::swap(lab[k], lab[j]);
            }
        }
        double c = cost(lab);
        bool improved = true;
        while (improved) {
            improved = false;
            for (int i = 0; i < M; ++i) {
                for (int j = i + 1; j < M; ++j) {
                    std::swap(lab[i], lab[j]);
                    const double cc = cost(lab);
                    if (cc + 1e-12 < c) {
                        c = cc;
                        improved = true;
                    } else {
                        std::swap(lab[i], lab[j]);
                    }
                }
            }
        }
        if (c < best_c) {
            best_c = c;
            best = lab;
        }
    }
    std::vector<cf> by_label(M);
    for (int i = 0; i < M; ++i) by_label[best[i]] = pts_in[i];
    (void)bits;
    return by_label;
}

std::vector<cf> normalized(std::vector<cf> p) {
    double e = 0.0;
    for (auto& x : p) e += std::norm(cd(x));
    const float s = static_cast<float>(1.0 / std::sqrt(e / p.size()));
    for (auto& x : p) x *= s;
    return p;
}

std::vector<cf> ring(int n, double r, double phase0) {
    std::vector<cf> v;
    for (int k = 0; k < n; ++k) {
        const double a = phase0 + 2.0 * kPi * k / n;
        v.emplace_back(static_cast<float>(r * std::cos(a)), static_cast<float>(r * std::sin(a)));
    }
    return v;
}

Constellation makeConstellation(const std::string& name) {
    Constellation c;
    c.name = name;
    std::vector<cf> pts;
    double op_snr_db = 10.0;
    if (name == "qpsk") {
        c.bits = 2;
        pts = ring(4, 1.0, kPi / 4);
        op_snr_db = 4.0;
    } else if (name == "8psk") {
        c.bits = 3;
        pts = ring(8, 1.0, kPi / 8);
        op_snr_db = 9.0;
    } else if (name == "16qam") {
        c.bits = 4;
        for (int i = -3; i <= 3; i += 2)
            for (int q = -3; q <= 3; q += 2) pts.emplace_back(float(i), float(q));
        op_snr_db = 12.0;
    } else if (name == "16apsk") {  // 4 + 12, ring ratio 2.7 (the R3/4 choice)
        c.bits = 4;
        auto a = ring(4, 1.0, kPi / 4), b = ring(12, 2.7, kPi / 12);
        pts.insert(pts.end(), a.begin(), a.end());
        pts.insert(pts.end(), b.begin(), b.end());
        op_snr_db = 12.0;
    } else if (name == "32apsk") {  // 4 + 12 + 16, ring ratios 2.84 / 5.27
        c.bits = 5;
        auto a = ring(4, 1.0, kPi / 4), b = ring(12, 2.84, kPi / 12), d = ring(16, 5.27, 0.0);
        pts.insert(pts.end(), a.begin(), a.end());
        pts.insert(pts.end(), b.begin(), b.end());
        pts.insert(pts.end(), d.begin(), d.end());
        op_snr_db = 15.0;
    } else {
        std::fprintf(stderr, "unknown --mod %s\n", name.c_str());
        std::exit(2);
    }
    pts = normalized(pts);
    const double sigma2 = std::pow(10.0, -op_snr_db / 10.0) / 2.0;
    c.pts = bsaLabel(pts, c.bits, sigma2);
    return c;
}

// Max-log LLRs, positive = bit 0 (the turbo decoder's convention), complex noise variance n0.
void demap(const Constellation& c, cf z, float n0, std::vector<float>& out) {
    const int M = static_cast<int>(c.pts.size());
    float d2[32];
    for (int s = 0; s < M; ++s) d2[s] = std::norm(z - c.pts[s]);
    for (int b = c.bits - 1; b >= 0; --b) {
        float m0 = 1e30f, m1 = 1e30f;
        for (int s = 0; s < M; ++s) {
            if ((s >> b) & 1) m1 = std::min(m1, d2[s]);
            else m0 = std::min(m0, d2[s]);
        }
        out.push_back((m1 - m0) / std::max(n0, 1e-6f));
    }
}

int slice(const Constellation& c, cf z) {
    int best = 0;
    float bd = 1e30f;
    for (int s = 0; s < static_cast<int>(c.pts.size()); ++s) {
        const float d = std::norm(z - c.pts[s]);
        if (d < bd) {
            bd = d;
            best = s;
        }
    }
    return best;
}

// ----------------------------------------------------------------------------- waveform

std::vector<float> rrcTaps(int sps, float alpha, int span_symbols) {
    const int n = 2 * span_symbols * sps + 1;
    std::vector<float> h(n);
    double energy = 0.0;
    for (int i = 0; i < n; ++i) {
        const double t = static_cast<double>(i - span_symbols * sps) / sps;  // in symbols
        double v;
        if (std::abs(t) < 1e-9) {
            v = 1.0 - alpha + 4.0 * alpha / kPi;
        } else if (alpha > 0 && std::abs(std::abs(4.0 * alpha * t) - 1.0) < 1e-9) {
            v = alpha / std::sqrt(2.0) *
                ((1.0 + 2.0 / kPi) * std::sin(kPi / (4.0 * alpha)) +
                 (1.0 - 2.0 / kPi) * std::cos(kPi / (4.0 * alpha)));
        } else {
            v = (std::sin(kPi * t * (1.0 - alpha)) +
                 4.0 * alpha * t * std::cos(kPi * t * (1.0 + alpha))) /
                (kPi * t * (1.0 - (4.0 * alpha * t) * (4.0 * alpha * t)));
        }
        h[i] = static_cast<float>(v);
        energy += v * v;
    }
    const float s = static_cast<float>(1.0 / std::sqrt(energy));
    for (auto& x : h) x *= s;
    return h;
}

std::vector<cf> mSequence63() {
    // x^6 + x + 1, BPSK
    std::vector<cf> s;
    uint32_t r = 1;
    for (int i = 0; i < 63; ++i) {
        const int b = r & 1;
        s.emplace_back(b ? -1.0f : 1.0f, 0.0f);
        const uint32_t fb = ((r >> 0) ^ (r >> 1)) & 1;
        r = (r >> 1) | (fb << 5);
    }
    return s;
}

std::vector<cf> uniqueWord(int n) {
    // A fixed QPSK sequence (constant amplitude, low autocorrelation sidelobes: a Chu sequence).
    std::vector<cf> u;
    for (int k = 0; k < n; ++k) {
        const double ph = kPi * k * k / n;
        u.emplace_back(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
    }
    return u;
}

struct FrameLayout {
    std::vector<cf> symbols;       // the whole frame at symbol rate
    std::vector<int8_t> known;     // 1 = training symbol
    std::vector<int> data_index;   // positions of data symbols, in order
    int preamble_len = 0;
};

FrameLayout buildFrame(const Params& p, const Constellation& c, const std::vector<int>& data_labels) {
    FrameLayout f;
    const auto m = mSequence63();
    for (int r = 0; r < 2; ++r) {
        for (auto s : m) {
            f.symbols.push_back(s);
            f.known.push_back(1);
        }
    }
    f.preamble_len = static_cast<int>(f.symbols.size());
    const auto uw = uniqueWord(p.uw_len);
    size_t k = 0;
    while (k < data_labels.size()) {
        for (auto s : uw) {
            f.symbols.push_back(s);
            f.known.push_back(1);
        }
        for (int i = 0; i < p.block_data && k < data_labels.size(); ++i, ++k) {
            f.data_index.push_back(static_cast<int>(f.symbols.size()));
            f.symbols.push_back(c.pts[data_labels[k]]);
            f.known.push_back(0);
        }
    }
    for (auto s : uw) {
        f.symbols.push_back(s);
        f.known.push_back(1);
    }
    return f;
}

std::vector<float> modulate(const Params& p, const std::vector<cf>& symbols,
                            const std::vector<float>& rrc, size_t lead_samples) {
    const int sps = kFs / p.baud;
    const size_t n = lead_samples + symbols.size() * sps + rrc.size() + lead_samples;
    std::vector<cf> bb(n, cf(0, 0));
    const int half = static_cast<int>(rrc.size() / 2);
    for (size_t k = 0; k < symbols.size(); ++k) {
        const size_t center = lead_samples + k * sps + half;
        for (size_t i = 0; i < rrc.size(); ++i) {
            const long idx = static_cast<long>(center) - half + static_cast<long>(i);
            if (idx >= 0 && idx < static_cast<long>(n)) bb[idx] += symbols[k] * rrc[i];
        }
    }
    std::vector<float> out(n);
    const double w = 2.0 * kPi * p.fc / kFs;
    for (size_t i = 0; i < n; ++i) {
        out[i] = static_cast<float>(std::sqrt(2.0) *
                                    (bb[i].real() * std::cos(w * i) - bb[i].imag() * std::sin(w * i)));
    }
    return out;
}

// ----------------------------------------------------------------------------- receiver

// T/2-spaced RLS decision-feedback equalizer over one frame. Returns the equalized data symbols
// and the error variance measured on training symbols.
struct RlsDfe {
    int nff, nfb, n;
    double lambda;
    std::vector<cd> w;
    std::vector<cd> P;   // n x n
    double q = 0.0;
    double traceP() const {
        double t = 0.0;
        for (int i = 0; i < n; ++i) t += P[static_cast<size_t>(i) * n + i].real();
        return t;
    }
    RlsDfe(int nff_, int nfb_, double lambda_) : nff(nff_), nfb(nfb_), n(nff_ + nfb_), lambda(lambda_) {
        w.assign(n, cd(0, 0));
        P.assign(static_cast<size_t>(n) * n, cd(0, 0));
        for (int i = 0; i < n; ++i) P[static_cast<size_t>(i) * n + i] = cd(100.0, 0);
    }
    cd output(const std::vector<cd>& u) const {
        cd y(0, 0);
        for (int i = 0; i < n; ++i) y += std::conj(w[i]) * u[i];
        return y;
    }
    double r = 0.0;  // Kalman measurement-noise variance (0: exponentially weighted RLS)
    void update(const std::vector<cd>& u, cd desired) {
        // k = P u / (lambda + u^H P u); e = d - w^H u; w += k e*; P = (P - k u^H P)/lambda
        std::vector<cd> Pu(n, cd(0, 0));
        for (int i = 0; i < n; ++i) {
            cd s(0, 0);
            for (int j = 0; j < n; ++j) s += P[static_cast<size_t>(i) * n + j] * u[j];
            Pu[i] = s;
        }
        cd denom(r > 0.0 ? r : lambda, 0);
        for (int i = 0; i < n; ++i) denom += std::conj(u[i]) * Pu[i];
        std::vector<cd> k(n);
        for (int i = 0; i < n; ++i) k[i] = Pu[i] / denom;
        const cd e = desired - output(u);
        for (int i = 0; i < n; ++i) w[i] += k[i] * std::conj(e);
        // uHP = (P^H u)^H = Pu^H since P is Hermitian
        for (int i = 0; i < n; ++i) {
            for (int j = 0; j < n; ++j) {
                P[static_cast<size_t>(i) * n + j] =
                    (P[static_cast<size_t>(i) * n + j] - k[i] * std::conj(Pu[j])) / (r > 0.0 ? 1.0 : lambda);
            }
        }
        // Keep P Hermitian (round-off otherwise breaks positive definiteness over thousands of updates).
        for (int i = 0; i < n; ++i) {
            for (int j = i + 1; j < n; ++j) {
                const cd a = P[static_cast<size_t>(i) * n + j], b = P[static_cast<size_t>(j) * n + i];
                const cd m = 0.5 * (a + std::conj(b));
                P[static_cast<size_t>(i) * n + j] = m;
                P[static_cast<size_t>(j) * n + i] = std::conj(m);
            }
            P[static_cast<size_t>(i) * n + i] = cd(P[static_cast<size_t>(i) * n + i].real(), 0.0);
        }
        if (q > 0.0) {
            for (int i = 0; i < n; ++i) P[static_cast<size_t>(i) * n + i] += q;
        }
    }
};

struct RxResult {
    bool ok = false;
    int passes = 1;
    float evm_db = 0.0f;
};

RxResult receive(const Params& p, const Constellation& c, const FrameLayout& f,
                 const std::vector<float>& rx, const std::vector<float>& rrc, size_t lead_samples,
                 float cfo_prior_hz, size_t info_bytes) {
    RxResult res;
    const int sps = kFs / p.baud;
    // Down-convert at the prior's frequency, matched filter.
    const size_t n = rx.size();
    std::vector<cf> bb(n);
    const double w = 2.0 * kPi * (p.fc + cfo_prior_hz) / kFs;
    for (size_t i = 0; i < n; ++i) {
        bb[i] = cf(static_cast<float>(rx[i] * std::cos(w * i) * std::sqrt(2.0)),
                   static_cast<float>(-rx[i] * std::sin(w * i) * std::sqrt(2.0)));
    }
    std::vector<cf> mf(n, cf(0, 0));
    const int half = static_cast<int>(rrc.size() / 2);
    for (size_t i = 0; i < n; ++i) {
        cf acc(0, 0);
        for (size_t t = 0; t < rrc.size(); ++t) {
            const long idx = static_cast<long>(i) + half - static_cast<long>(t);
            if (idx >= 0 && idx < static_cast<long>(n)) acc += bb[idx] * rrc[t];
        }
        mf[i] = acc;
    }
    // Timing: correlate the first preamble copy over a window around the nominal start (the
    // channel and the IF filter add group delay; search +-40 ms).
    const auto m = mSequence63();
    const long nominal = static_cast<long>(lead_samples + rrc.size() / 2);
    const long search = kFs / 8;  // +-125 ms: the channel models' analytic filters delay up to ~62 ms
    long best_t = nominal;
    double best_v = -1.0;
    for (long t0 = nominal - search; t0 <= nominal + search; ++t0) {
        cd acc(0, 0), acc2(0, 0);
        for (int k = 0; k < 63; ++k) {
            const long i1 = t0 + static_cast<long>(k) * sps;
            const long i2 = i1 + 63L * sps;
            if (i1 < 0 || i2 >= static_cast<long>(n)) {
                acc = 0;
                break;
            }
            acc += cd(mf[i1]) * std::conj(cd(m[k]));
            acc2 += cd(mf[i2]) * std::conj(cd(m[k]));
        }
        const double v = std::norm(acc) + std::norm(acc2);
        if (v > best_v) {
            best_v = v;
            best_t = t0;
        }
    }
    // Fine CFO: the second copy against the first (63 symbols apart).
    cd corr(0, 0);
    for (int k = 0; k < 63; ++k) {
        const long i1 = best_t + static_cast<long>(k) * sps;
        const long i2 = i1 + 63L * sps;
        corr += cd(mf[i2]) * std::conj(cd(mf[i1]));
    }
    const double dphi = std::arg(corr);
    const double fine_hz = dphi / (2.0 * kPi * 63.0 / p.baud);
    if (p.verbose) {
        std::fprintf(stderr, "timing %+ld samples from nominal, corr %.3g, fine CFO %+.2f Hz\n",
                     best_t - nominal, best_v, fine_hz);
    }
    // Derotate.
    for (size_t i = 0; i < n; ++i) {
        const double ph = -2.0 * kPi * fine_hz * static_cast<double>(i) / kFs;
        mf[i] *= cf(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
    }
    // T/2 samples around each symbol instant; the equalizer's centre tap at the symbol.
    const int half_sps = sps / 2;
    auto sampleAt = [&](long idx) -> cd {
        if (idx < 0 || idx >= static_cast<long>(n)) return cd(0, 0);
        return cd(mf[idx]);
    };
    // Scale: the preamble's mean amplitude to 1 (the equalizer starts near unity gain).
    double amp = 0.0;
    for (int k = 0; k < 126; ++k) amp += std::abs(sampleAt(best_t + static_cast<long>(k) * sps));
    amp /= 126.0;
    const double g = amp > 1e-9 ? 1.0 / amp : 1.0;

    // Noise at the matched-filter output, measured on the silence before the burst (a receiver
    // measures its noise between transmissions), and its correlation across the T/2 taps.
    double noise_mf = 0.0;
    {
        const long lo = static_cast<long>(rrc.size());
        const long hi = std::max(lo + 1, best_t - 2 * static_cast<long>(rrc.size()));
        for (long i = lo; i < hi; ++i) noise_mf += std::norm(cd(mf[i]));
        noise_mf = noise_mf / static_cast<double>(hi - lo) * g * g;
    }
    std::vector<double> ncorr(static_cast<size_t>(p.nff), 0.0);  // c[d], d = |i - j| in T/2 steps
    {
        double e0 = 0.0;
        for (float t : rrc) e0 += static_cast<double>(t) * t;
        for (int d = 0; d < p.nff; ++d) {
            double acc = 0.0;
            for (size_t t = 0; t + static_cast<size_t>(d * half_sps) < rrc.size(); ++t) {
                acc += static_cast<double>(rrc[t]) * rrc[t + static_cast<size_t>(d * half_sps)];
            }
            ncorr[static_cast<size_t>(d)] = acc / e0;
        }
    }
    auto ffNoiseGain = [&](const std::vector<cd>& w) {
        cd acc(0, 0);
        for (int i = 0; i < p.nff; ++i) {
            for (int j = 0; j < p.nff; ++j) {
                acc += std::conj(w[i]) * w[j] * ncorr[static_cast<size_t>(std::abs(i - j))];
            }
        }
        return acc.real();
    };
    double excess = 0.0;  // training error beyond the predicted noise (ISI, tracking lag), smoothed

    std::vector<int> fb_label;  // empty: decision-directed (pass 1)
    int blk_wrong = 0, blk_n = 0;
    double blk_var = 0.0, blk_pow = 0.0;
    const int passes = std::max(1, p.passes);
    for (int pass = 0; pass < passes; ++pass) {
        RlsDfe eq(p.nff, p.nfb, p.rls_lambda);
        eq.q = p.q;
        eq.w[p.nff / 2] = cd(1.0, 0.0);
        std::vector<cd> fb_hist(p.nfb, cd(0, 0));
        std::vector<cd> u(p.nff + p.nfb);
        double train_err = 0.0;
        int train_n = 0;
        double block_err = 1e-2;  // running error variance from training symbols
        // Second-order DD phase tracker.
        double ph = 0.0, freq = 0.0;
        const double kp = p.pll ? 0.05 : 0.0, ki = p.pll ? 0.002 : 0.0;
        std::vector<cf> data_out;
        std::vector<float> data_var;
        data_out.reserve(f.data_index.size());
        const int total = static_cast<int>(f.symbols.size());
        for (int k = 0; k < total; ++k) {
            const long t = best_t + static_cast<long>(k) * sps;
            for (int i = 0; i < p.nff; ++i) {
                const long idx = t + static_cast<long>(i - p.nff / 2) * half_sps;
                u[i] = sampleAt(idx) * g * std::polar(1.0, -ph);
            }
            const bool uw_start = k >= f.preamble_len &&
                                  (k - f.preamble_len) % (p.uw_len + p.block_data) == 0;
            if (p.uw_anchor && uw_start && !p.genie) {
                // The equalizer's output over this unique word with the weights frozen; the LS
                // complex gain a = sum d y* / sum |y|^2 maps it onto the known symbols. Applying
                // it (w <- conj(a) w) undoes a rotation slip or a gain error since the last word.
                cd num(0, 0);
                double den = 0.0;
                std::vector<cd> hist(fb_hist), uu(u.size());
                for (int j = 0; j < p.uw_len && k + j < total; ++j) {
                    const long tj = best_t + static_cast<long>(k + j) * sps;
                    for (int i = 0; i < p.nff; ++i) {
                        uu[i] = sampleAt(tj + static_cast<long>(i - p.nff / 2) * half_sps) * g * std::polar(1.0, -ph);
                    }
                    for (int i = 0; i < p.nfb; ++i) uu[p.nff + i] = hist[i];
                    const cd yj = eq.output(uu);
                    const cd dj = cd(f.symbols[k + j]);
                    num += dj * std::conj(yj);
                    den += std::norm(yj);
                    for (int i = p.nfb - 1; i > 0; --i) hist[i] = hist[i - 1];
                    if (p.nfb > 0) hist[0] = dj;
                }
                if (den > 1e-12) {
                    const cd a = num / den;
                    for (auto& wi : eq.w) wi *= std::conj(a);
                }
            }
            for (int i = 0; i < p.nfb; ++i) u[p.nff + i] = fb_hist[i];
            const cd y = eq.output(u);
            cd decided;
            if (f.known[k]) {
                decided = cd(f.symbols[k]);
                const double e2 = std::norm(decided - y);
                if (p.nis_reset && p.q > 0.0 && k >= f.preamble_len) {
                    // Normalized innovation squared of a KNOWN symbol: e2 / (u^H P u + R) is
                    // chi-square with 2 degrees of freedom while the tracker is right. Past
                    // -2 ln(0.001) the weights are wrong by about e2 / |u|^2 per tap: add that.
                    cd uPu(0, 0);
                    for (int i = 0; i < eq.n; ++i) {
                        cd row(0, 0);
                        for (int j = 0; j < eq.n; ++j) row += eq.P[static_cast<size_t>(i) * eq.n + j] * u[j];
                        uPu += std::conj(u[i]) * row;
                    }
                    const double r_now = std::max(noise_mf * ffNoiseGain(eq.w) + excess, 1e-4);
                    const double nis = e2 / (uPu.real() + r_now);
                    if (nis > -2.0 * std::log(0.001)) {
                        double un = 0.0;
                        for (const auto& ui : u) un += std::norm(ui);
                        const double add = e2 / std::max(un, 1e-9);
                        for (int i = 0; i < eq.n; ++i) eq.P[static_cast<size_t>(i) * eq.n + i] += add;
                    }
                }
                if (p.verbose && k >= f.preamble_len && (k - f.preamble_len) % (p.uw_len + p.block_data) == p.uw_len - 1) {
                    double upow = 0.0;
                    for (int i = 0; i < p.nff; ++i) upow += std::norm(u[i]);
                    std::fprintf(stderr, "  sym %d: |e|^2 %.3f  |y| %.2f  in-pow %.3f  trP %.3g\n", k,
                                 std::norm(cd(f.symbols[k]) - y), std::abs(y), upow / p.nff, eq.traceP());
                }
                if (k >= 30) {  // past the equalizer's first convergence
                    train_err += e2;
                    ++train_n;
                    block_err = 0.9 * block_err + 0.1 * e2;
                    excess = 0.9 * excess + 0.1 * std::max(0.0, e2 - noise_mf * ffNoiseGain(eq.w));
                }
            } else {
                if (p.genie) decided = cd(f.symbols[k]);
            else if (!fb_label.empty()) decided = cd(c.pts[fb_label[data_out.size()]]);
            else decided = cd(c.pts[slice(c, cf(y))]);
            if (p.verbose && pass == 0) {
                const bool wrong = std::norm(decided - cd(f.symbols[k])) > 1e-6;
                blk_wrong += wrong ? 1 : 0;
                ++blk_n;
                blk_var += noise_mf * ffNoiseGain(eq.w) + excess;
                blk_pow += std::norm(eq.w[p.nff / 2]);
                if (blk_n == p.block_data) {
                    std::fprintf(stderr, "  block ending sym %d: SER %5.1f%%  pred-var %.3f (%.1f dB)  |w_c|^2 %.2f\n", k,
                                 100.0 * blk_wrong / blk_n, blk_var / blk_n,
                                 -10.0 * std::log10(blk_var / blk_n + 1e-12), blk_pow / blk_n);
                    blk_wrong = blk_n = 0;
                    blk_var = blk_pow = 0.0;
                }
            }
                data_out.push_back(cf(y));
                data_var.push_back(static_cast<float>(
                    p.noise_llr ? noise_mf * ffNoiseGain(eq.w) + excess : block_err));
            }
            // Phase tracking on the decision.
            const double perr = std::arg(y * std::conj(decided));
            freq += ki * perr;
            ph += kp * perr + freq;
            if (p.q > 0.0) eq.r = std::max(p.noise_llr ? noise_mf * ffNoiseGain(eq.w) + excess : block_err, 1e-4);
            eq.update(u, decided);
            for (int i = p.nfb - 1; i > 0; --i) fb_hist[i] = fb_hist[i - 1];
            if (p.nfb > 0) fb_hist[0] = decided;
        }
        res.evm_db = train_n > 0 ? static_cast<float>(-10.0 * std::log10(train_err / train_n + 1e-12)) : 0.0f;
        std::vector<float> llr;
        llr.reserve(data_out.size() * c.bits);
        for (size_t i = 0; i < data_out.size(); ++i) demap(c, data_out[i], data_var[i], llr);
        llr.resize(static_cast<size_t>(p.air_bits));
        ultra::fec::turbo::DecodeOptions dopt;
        dopt.want_air_posterior = pass + 1 < passes;
        const auto dec = ultra::fec::turbo::decode(llr, info_bytes, dopt);
        res.passes = pass + 1;
        if (dec.crc_ok || pass + 1 >= passes) {
            res.ok = dec.crc_ok;
            break;
        }
        // The decoder's belief about every data symbol becomes the next pass's decisions:
        // the equalizer adapts and feeds back on them instead of on its own slicer.
        fb_label.assign(data_out.size(), 0);
        for (size_t d = 0; d < data_out.size(); ++d) {
            int lab = 0;
            bool all_air = true;
            for (int b = 0; b < c.bits; ++b) {
                const size_t bit = d * static_cast<size_t>(c.bits) + static_cast<size_t>(b);
                if (bit >= dec.air_posterior.size()) {
                    all_air = false;
                    break;
                }
                lab = (lab << 1) | (dec.air_posterior[bit] < 0.0f ? 1 : 0);
            }
            fb_label[d] = all_air ? lab : slice(c, data_out[d]);
        }
    }
    return res;
}

// ----------------------------------------------------------------------------- driver

double rateValue(const std::string& r) {
    if (r == "r1_4") return 0.25;
    if (r == "r1_3") return 1.0 / 3.0;
    if (r == "r1_2") return 0.5;
    if (r == "r2_3") return 2.0 / 3.0;
    if (r == "r3_4") return 0.75;
    if (r == "r5_6") return 5.0 / 6.0;
    std::fprintf(stderr, "unknown --rate %s\n", r.c_str());
    std::exit(2);
}

occ::ChannelType channelType(const std::string& s) {
    if (s == "awgn") return occ::ChannelType::AWGN;
    if (s == "good") return occ::ChannelType::GOOD;
    if (s == "moderate") return occ::ChannelType::MODERATE;
    if (s == "poor") return occ::ChannelType::POOR;
    std::fprintf(stderr, "unknown --channel %s\n", s.c_str());
    std::exit(2);
}

void runPoint(const Params& p, const Constellation& c, float snr_db) {
    const int sps = kFs / p.baud;
    const auto rrc = rrcTaps(sps, p.alpha, 6);
    const double R = rateValue(p.rate);
    // Info bytes as the OFDM frame's turbo rate matching: K = rate x N, minus the CRC.
    const size_t k_bits = static_cast<size_t>(std::floor(R * p.air_bits / 8.0)) * 8;
    const size_t info_bytes = k_bits / 8 - ultra::fec::turbo::kCrcBytes;
    const size_t lead = kFs / 5;
    int ok = 0;
    double papr_sum = 0.0;
    double evm_sum = 0.0;
    double frame_s = 0.0;
    double preamble_s = 0.0;
    uint64_t rng_state = p.seed * 0x9E3779B97F4A7C15ull + static_cast<uint64_t>(snr_db * 100);
    for (int fr = 0; fr < p.frames; ++fr) {
        ultra::Bytes info(info_bytes);
        for (auto& b : info) b = static_cast<uint8_t>(ultra::fec::turbo::splitmix64Next(rng_state));
        const auto air = ultra::fec::turbo::encode(info, p.air_bits);
        // Bits -> labels, MSB first; pad the last symbol with random bits.
        std::vector<int> labels;
        int acc = 0, nb = 0;
        for (int i = 0; i < p.air_bits; ++i) {
            const int bit = (air[static_cast<size_t>(i) / 8] >> (7 - i % 8)) & 1;
            acc = (acc << 1) | bit;
            if (++nb == c.bits) {
                labels.push_back(acc);
                acc = 0;
                nb = 0;
            }
        }
        if (nb > 0) {
            while (nb < c.bits) {
                acc = (acc << 1) | static_cast<int>(ultra::fec::turbo::splitmix64Next(rng_state) & 1);
                ++nb;
            }
            labels.push_back(acc);
        }
        const auto frame = buildFrame(p, c, labels);
        auto tx = modulate(p, frame.symbols, rrc, lead);
        // Peak-to-average ratio of the active part, before normalization.
        double pk = 0.0, pw = 0.0;
        size_t act = 0;
        for (float s : tx) {
            pk = std::max(pk, static_cast<double>(std::abs(s)));
            if (std::abs(s) > 1e-6) {
                pw += static_cast<double>(s) * s;
                ++act;
            }
        }
        papr_sum += 10.0 * std::log10(pk * pk / (pw / std::max<size_t>(1, act)));
        ultra::sim::normalizeTxBurstForHardware(tx, p.tx_peak);
        occ::ChannelConfig cc;
        cc.type = channelType(p.channel);
        cc.snr_db = snr_db;
        cc.seed = p.seed * 1000003ull + static_cast<uint64_t>(fr);
        cc.cfo_hz = p.cfo_hz;
        if (p.rx_filter) {
            cc.rx_filter_low_hz = 1250.0f;
            cc.rx_filter_high_hz = 1750.0f;
        }
        occ::RngRoot root(cc.seed);
        auto ch = occ::createChannelModel(cc, root, "sc_bench");
        std::vector<float> rx;
        ch->process(tx, rx);
        const auto r = receive(p, c, frame, rx, rrc, lead, p.cfo_hz + p.cfo_prior_err_hz, info_bytes);
        if (r.ok) ++ok;
        evm_sum += r.evm_db;
        frame_s = static_cast<double>(frame.symbols.size()) / p.baud;
        preamble_s = static_cast<double>(frame.preamble_len) / p.baud;
    }
    const double fer = 1.0 - static_cast<double>(ok) / p.frames;
    // A burst sends one preamble for its 4 frames (as OFDM_NARROW sends one anchor per burst):
    // the frame's share is a quarter of it.
    const double frame_in_burst_s = frame_s - preamble_s + preamble_s / 4.0;
    const double goodput = (1.0 - fer) * info_bytes * 8.0 / frame_in_burst_s;
    std::printf("%-7s %-5s %-8s snr %5.1f dB  FER %5.1f%%  (%d/%d)  frame %.2f s (in a 4-frame "
                "burst %.2f s)  %4zu B  goodput %6.0f bps  raw %6.0f bps  PAPR %.1f dB  "
                "train-EVM %.1f dB\n",
                c.name.c_str(), p.rate.c_str(), p.channel.c_str(), snr_db, 100.0 * fer,
                p.frames - ok, p.frames, frame_s, frame_in_burst_s, info_bytes, goodput,
                info_bytes * 8.0 / frame_in_burst_s, papr_sum / p.frames, evm_sum / p.frames);
    std::fflush(stdout);
}

}  // namespace

int main(int argc, char** argv) {
    Params p;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "%s needs a value\n", a.c_str());
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "--mod") p.mod = next();
        else if (a == "--rate") p.rate = next();
        else if (a == "--channel") p.channel = next();
        else if (a == "--snr") p.snr_db = std::stof(next());
        else if (a == "--frames") p.frames = std::stoi(next());
        else if (a == "--seed") p.seed = std::stoull(next());
        else if (a == "--sweep") p.sweep = true;
        else if (a == "--snr-from") p.snr_from = std::stof(next());
        else if (a == "--snr-to") p.snr_to = std::stof(next());
        else if (a == "--snr-step") p.snr_step = std::stof(next());
        else if (a == "--baud") p.baud = std::stoi(next());
        else if (a == "--alpha") p.alpha = std::stof(next());
        else if (a == "--cfo") p.cfo_hz = std::stof(next());
        else if (a == "--uw") p.uw_len = std::stoi(next());
        else if (a == "--block") p.block_data = std::stoi(next());
        else if (a == "--lambda") p.rls_lambda = std::stof(next());
        else if (a == "--nff") p.nff = std::stoi(next());
        else if (a == "--nfb") p.nfb = std::stoi(next());
        else if (a == "--no-rx-filter") p.rx_filter = false;
        else if (a == "--air-bits") p.air_bits = std::stoi(next());
        else if (a == "--verbose") p.verbose = true;
        else if (a == "--pll") p.pll = true;
        else if (a == "--q") p.q = std::stod(next());
        else if (a == "--genie") p.genie = true;
        else if (a == "--passes") p.passes = std::stoi(next());
        else if (a == "--no-uw-anchor") p.uw_anchor = false;
        else if (a == "--no-nis-reset") p.nis_reset = false;
        else if (a == "--block-llr") p.noise_llr = false;
        else {
            std::fprintf(stderr, "unknown option %s\n", a.c_str());
            return 2;
        }
    }
    if (kFs % p.baud != 0 || (kFs / p.baud) % 2 != 0) {
        std::fprintf(stderr, "--baud must divide 48000 into an even samples-per-symbol\n");
        return 2;
    }
    const auto c = makeConstellation(p.mod);
    if (p.sweep) {
        for (float s = p.snr_from; s <= p.snr_to + 1e-3f; s += p.snr_step) runPoint(p, c, s);
    } else {
        runPoint(p, c, p.snr_db);
    }
    return 0;
}

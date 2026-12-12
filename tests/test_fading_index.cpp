// test_fading_index.cpp - the OFDM fading index (INV-OFDM-FADING-INDEX-001, src/ofdm/fading_index.hpp).
//
// Part A, the estimator on synthetic LTS carrier powers (X_k = H_k + e_k, e ~ CN(0, s2)):
//   A1 no noise model: a flat channel's reading is unbiased at every per-carrier SNR (0, 10, 30 dB);
//   A2 two-path fading snapshots (the ITU presets' channel) read above the AWGN boundary;
//   A3 a smooth static response (TX audio filter + IF filter skirts) reads as fading on the first
//      frame and as AWGN once the session holds decorrelated frames;
//   A4 the static profile cannot hide fading: fading that is independent between frames, and fading
//      that moves slowly (correlated over seconds), keep their reading after the profile exists;
//   A5 carriers the static response puts below the noise (outside an IF passband) are left out;
//   A6 at 5 dB per carrier one frame cannot resolve the boundary (unpublished); the pooled readings
//      read the flat channel as AWGN and the fading one as fading.
//   A7 a flat frame's profiled z = c / sqrt(var) stays within the no-fading null whatever the
//      profile's length: K = 1, 2, 3, 8 decorrelated frames, 0 / 5 / 10 / 20 dB per carrier, with and
//      without a static response (the profile's own estimation noise is in var; without it sd was
//      1.9-2.6 at K = 1 and 10-20 dB, 27-41 of 600 frames above 3).
// Part B, the production receiver (StreamingEncoder -> peak control + peak-limited TX -> channel ->
// one connected StreamingDecoder per session, as tools/fading_index_sweep): with the GUI's 101-tap TX
// filter and a radio IF filter, AWGN 5 and 20 dB read below kFadingAwgnMax once the session holds a
// decorrelated frame; ITU Good and Moderate 20 dB read above it.

#include "ultra/in_band.hpp"
#include "gui/modem/streaming_decoder.hpp"
#include "gui/modem/streaming_encoder.hpp"
#include "ofdm/fading_index.hpp"
#include "ofdm/pilot_pattern.hpp"
#include "ota_channel_core/channel.hpp"
#include "ota_channel_core/models.hpp"
#include "protocol/connection_policy.hpp"
#include "protocol/evm_rate_selector.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/waveform_selection.hpp"
#include "ultra/dsp.hpp"
#include "ultra/logging.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "ultra/peak_control.hpp"
#include "ultra/tx_burst_normalization.hpp"
#include "ultra/types.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <memory>
#include <random>
#include <span>
#include <vector>

using namespace ultra;
namespace fi = ultra::ofdm::fading_index;
namespace occ = ultra::ota_channel_core;
namespace v2 = ultra::protocol::v2;

namespace {

int g_failures = 0;
void check(bool ok, const char* what) {
    std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) ++g_failures;
}

using Cx = std::complex<double>;
constexpr double kPi = 3.14159265358979323846;
constexpr size_t kCarriers = 59;          // the wideband grid
constexpr double kSpacingHz = 46.875;     // 48000 / 1024
const float kAwgnMax = protocol::kFadingAwgnMax;
const double kTc = static_cast<double>(protocol::connection_policy::coherenceTimeMsForDoppler(
                       protocol::connection_policy::kGoodHFDesignDopplerHz)) / 1000.0;
const double kHorizon =
    kTc * static_cast<double>(protocol::connection_policy::kConnectWireSnrFreshTcMultiple);

// The decoder's configuration (StreamingDecoder::fadingIndexConfig).
fi::SessionIndex session() { return fi::SessionIndex({kTc, kHorizon, kAwgnMax}); }

// A Gaussian draw the same on every platform: std::normal_distribution's algorithm is the library's
// (libc++ and MSVC draw different streams from one seed), mt19937's output is the standard's. Box-Muller
// on two 32-bit draws, no cached second value, so a call always consumes exactly two words.
struct Gauss {
    double sd;
    explicit Gauss(double s) : sd(s) {}
    template <class Rng>
    double operator()(Rng& rng) const {
        const double u1 = (static_cast<double>(rng() & 0xFFFFFFFFu) + 0.5) / 4294967296.0;
        const double u2 = (static_cast<double>(rng() & 0xFFFFFFFFu) + 0.5) / 4294967296.0;
        return sd * std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * 3.14159265358979323846 * u2);
    }
};

// One frame's 2-LTS averaged estimate of channel h at per-carrier SNR snr_db (|h|^2 mean 1).
fi::LtsPowers observe(const std::vector<Cx>& h, double snr_db, std::mt19937& rng) {
    const double s2 = std::pow(10.0, -snr_db / 10.0);
    const Gauss g(std::sqrt(s2 / 2.0));
    fi::LtsPowers f;
    f.noise_var = s2;
    f.power.resize(h.size());
    for (size_t k = 0; k < h.size(); ++k) {
        f.power[k] = static_cast<float>(std::norm(h[k] + Cx(g(rng), g(rng))));
    }
    return f;
}

std::vector<Cx> flat() { return std::vector<Cx>(kCarriers, Cx(1.0, 0.0)); }

// Two equal-mean-power Rayleigh paths tau apart, as the ITU-R F.1487 presets.
std::vector<Cx> twoPath(double tau_s, std::mt19937& rng) {
    const Gauss g(std::sqrt(0.25));
    const Cx a1(g(rng), g(rng)), a2(g(rng), g(rng));
    std::vector<Cx> h(kCarriers);
    for (size_t k = 0; k < kCarriers; ++k) {
        const double f = (static_cast<double>(k) - kCarriers / 2.0) * kSpacingHz;
        h[k] = a1 + a2 * std::polar(1.0, -2.0 * kPi * f * tau_s);
    }
    return h;
}

// A smooth static amplitude response: the band's edge carriers rolled off as a transmitter audio
// filter and an IF filter skirt do (to -8 dB at the outermost carrier).
std::vector<double> staticShape() {
    std::vector<double> a(kCarriers, 1.0);
    for (size_t k = 0; k < kCarriers; ++k) {
        const double x = std::abs((static_cast<double>(k) - (kCarriers - 1) / 2.0) / ((kCarriers - 1) / 2.0));
        if (x > 0.6) a[k] = std::pow(10.0, -8.0 * ((x - 0.6) / 0.4) * ((x - 0.6) / 0.4) / 20.0);
    }
    return a;
}

std::vector<Cx> shaped(std::vector<Cx> h, const std::vector<double>& a) {
    for (size_t k = 0; k < h.size(); ++k) h[k] *= a[k];
    return h;
}

double quantile(std::vector<double> v, double p) {
    if (v.empty()) return NAN;
    std::sort(v.begin(), v.end());
    return v[static_cast<size_t>(std::lround(p * static_cast<double>(v.size() - 1)))];
}

void partA() {
    std::printf("A. estimator on synthetic LTS powers (AWGN boundary %.3f)\n", kAwgnMax);
    std::mt19937 rng(20261205);

    // A1: a flat channel at three per-carrier SNRs: the reading is unbiased (no noise model), its
    // mean c within 3 standard errors of 0; single frames cross the boundary rarely at >= 10 dB.
    for (double snr : {0.0, 10.0, 30.0}) {
        std::vector<double> v;
        double c_sum = 0.0, c_sq = 0.0;
        const int n = 400;
        for (int t = 0; t < n; ++t) {
            const auto r = fi::frameReading(observe(flat(), snr, rng));
            c_sum += r.c;
            c_sq += r.c * r.c;
            v.push_back(fi::indexOf(r.c));
        }
        const double mean = c_sum / n, se = std::sqrt(std::max(0.0, c_sq / n - mean * mean) / n);
        const double p90 = quantile(v, 0.9);
        char what[200];
        std::snprintf(what, sizeof(what),
                      "A1 flat channel, %2.0f dB per carrier: mean c %+.4f (SE %.4f), single-frame p90 "
                      "index %.3f", snr, mean, se, p90);
        check(std::abs(mean) <= 3.0 * se + 1e-6 && (snr < 10.0 || p90 < kAwgnMax), what);
    }

    // A2: ITU Good / Moderate / Poor two-path snapshots at 15 dB per carrier.
    for (double tau : {0.5e-3, 1.0e-3, 2.0e-3}) {
        std::vector<double> v;
        for (int t = 0; t < 400; ++t) v.push_back(fi::frameIndex(observe(twoPath(tau, rng), 15.0, rng)));
        const double above = static_cast<double>(std::count_if(v.begin(), v.end(), [](double x) {
                                  return x >= kAwgnMax;
                              })) / static_cast<double>(v.size());
        char what[160];
        std::snprintf(what, sizeof(what),
                      "A2 two-path tau %.1f ms: median %.3f, %.0f %% of snapshots above the boundary",
                      tau * 1e3, quantile(v, 0.5), 100.0 * above);
        // Snapshots whose two paths happen to differ greatly in power are genuinely shallow.
        check(quantile(v, 0.5) >= 0.2 && above >= 0.8, what);
    }

    // A3: a static response on a flat channel, frames 1.5 s apart.
    {
        const auto a = staticShape();
        auto s = session();
        double first = NAN;
        std::vector<double> later;
        for (int j = 0; j < 30; ++j) {
            const double t = 1.5 * j;
            const auto f = observe(shaped(flat(), a), 20.0, rng);
            s.add(f, t);
            const double idx = s.published(t);
            if (j == 0) first = idx;
            if (t >= kHorizon + kTc) later.push_back(idx);
        }
        char what[200];
        std::snprintf(what, sizeof(what),
                      "A3 static response: first frame %.3f (reads fading), once its readings are made "
                      "against the profile p90 %.3f (AWGN)", first, quantile(later, 0.9));
        check(first >= kAwgnMax && quantile(later, 0.9) < kAwgnMax, what);
    }

    // A4a: static response x fading independent between frames (Moderate/Poor-like, 1.5 s apart).
    // A4b: static response x slowly moving fading (an AR(1) channel decorrelating over ~4 s,
    // ITU Good-like), frames 1.5 s apart. Reference: the same frames without the static response,
    // single-frame index (what the channel's fading alone reads).
    for (int slow = 0; slow <= 1; ++slow) {
        const auto a = staticShape();
        auto s = session();
        std::vector<double> with_profile, reference;
        const Gauss g(std::sqrt(0.25));
        Cx a1(g(rng), g(rng)), a2(g(rng), g(rng));
        const double rho = slow ? std::exp(-1.5 / 4.0) : 0.0;  // field correlation frame to frame
        const double inn = std::sqrt(1.0 - rho * rho);
        for (int j = 0; j < 120; ++j) {
            const double t = 1.5 * j;
            a1 = rho * a1 + inn * Cx(g(rng), g(rng));
            a2 = rho * a2 + inn * Cx(g(rng), g(rng));
            std::vector<Cx> h(kCarriers);
            for (size_t k = 0; k < kCarriers; ++k) {
                const double fr = (static_cast<double>(k) - kCarriers / 2.0) * kSpacingHz;
                h[k] = a1 + a2 * std::polar(1.0, -2.0 * kPi * fr * 1.0e-3);
            }
            const auto f = observe(shaped(h, a), 20.0, rng);
            s.add(f, t);
            const double idx = s.published(t);
            if (t >= kHorizon + kTc) {
                with_profile.push_back(idx);
                reference.push_back(fi::frameIndex(observe(h, 20.0, rng)));
            }
        }
        const double m_with = quantile(with_profile, 0.5), m_ref = quantile(reference, 0.5);
        char what[200];
        std::snprintf(what, sizeof(what),
                      "A4%c %s fading under a static response: published median %.3f against the "
                      "response-free single-frame %.3f (not hidden: >= 0.85x)", slow ? 'b' : 'a',
                      slow ? "slow (rho 0.69/frame)" : "independent", m_with, m_ref);
        check(m_with >= 0.85 * m_ref && m_with >= kAwgnMax, what);
    }

    // A5: six edge carriers 30 dB down (outside an IF passband), 10 dB per carrier.
    {
        std::vector<double> a(kCarriers, 1.0);
        for (size_t k = 0; k < 3; ++k) a[k] = a[kCarriers - 1 - k] = std::pow(10.0, -30.0 / 20.0);
        auto s = session();
        std::vector<double> later;
        for (int j = 0; j < 30; ++j) {
            const double t = 1.5 * j;
            const auto f = observe(shaped(flat(), a), 10.0, rng);
            s.add(f, t);
            const double idx = s.published(t);
            if (t >= kHorizon + kTc) later.push_back(idx);
        }
        char what[160];
        std::snprintf(what, sizeof(what),
                      "A5 carriers below the noise left out: p90 %.3f once the profile reads them",
                      quantile(later, 0.9));
        check(quantile(later, 0.9) < kAwgnMax, what);
    }

    // A6: resolution at a low per-carrier SNR (5 dB on the 2-LTS estimate, 2 dB per symbol: a wideband
    // session near the OFDM floor, which the gate's AWGN 3 dB recordings read). One
    // frame cannot tell AWGN from fading: unpublished (NaN). Pooled over the horizon, the flat channel
    // reads AWGN and an ITU Moderate-like channel (independent between frames) reads fading.
    for (int fading = 0; fading <= 1; ++fading) {
        auto s = session();
        double first = 0.0;
        std::vector<double> later;
        size_t unresolved_later = 0;
        for (int j = 0; j < 40; ++j) {
            const double t = 1.0 * j;
            const auto f = observe(fading ? twoPath(1.0e-3, rng) : flat(), 5.0, rng);
            s.add(f, t);
            const double idx = s.published(t);
            if (j == 0) first = idx;
            if (t >= kHorizon) {
                if (std::isfinite(idx)) later.push_back(idx); else ++unresolved_later;
            }
        }
        const double med = quantile(later, 0.5);
        char what[220];
        std::snprintf(what, sizeof(what),
                      "A6 %s at 5 dB per carrier: first frame %s, pooled median %.3f over %zu frames "
                      "(%zu unresolved)", fading ? "two-path fading" : "flat channel",
                      std::isfinite(first) ? "published" : "unresolved (NaN)", med, later.size(),
                      unresolved_later);
        check(!std::isfinite(first) && later.size() >= 10 &&
                  (fading ? med >= kAwgnMax : quantile(later, 0.9) < kAwgnMax),
              what);
    }
}

// ── Part B: the production receiver ──

struct Session {
    occ::ChannelType channel;
    const char* name;
    float snr_db;
};

ModemConfig wideGeometry() {
    ModemConfig cfg = presets::balanced();
    cfg.sample_rate = 48000;
    cfg.modulation = Modulation::QPSK;
    cfg.code_rate = CodeRate::R1_2;
    cfg.use_pilots = true;
    cfg.pilot_spacing = ofdm_link_adaptation::recommendedPilotSpacing(cfg.modulation, cfg.code_rate);
    return cfg;
}

// The decoder-published index after each frame from the first one a coherence time into the session.
std::vector<double> runSession(const Session& s, uint64_t seed, int frames) {
    const ModemConfig cfg = wideGeometry();
    const auto wf = protocol::WaveformMode::OFDM_CHIRP;
    const int cw = protocol::connection_policy::recommendCWCount(cfg.modulation, cfg.code_rate, wf);
    gui::StreamingEncoder enc;
    enc.setMode(wf);
    enc.setOFDMConfig(cfg);
    enc.setDataMode(cfg.modulation, cfg.code_rate);
    enc.setFixedFrameCodewords(cw);
    gui::StreamingDecoder dec;
    dec.setLogPrefix("FIDX");
    dec.setConnectedOFDMMode(wf, cfg, cfg.modulation, cfg.code_rate);
    dec.setFixedFrameCodewords(cw);
    occ::SimulatedChannel ch;
    ch.setTxBurstNormalizationEnabled(false);
    ch.setSeed(seed);
    ch.configure(s.snr_db, s.channel);
    ch.setTxCFO(7.3f);
    // A radio IF filter (300-2700 Hz) on the receive side; the GUI's 101-tap filter on transmit.
    occ::RxBandpassChannelModel ifr(std::make_unique<occ::PassthroughChannelModel>(), 300.0f, 2700.0f,
                                    48000u);
    FIRFilter txf = ultra::in_band::filter();
    uint64_t pos = 0;
    auto pump = [&](size_t n) {
        for (size_t done = 0; done < n;) {
            const size_t take = std::min<size_t>(4800, n - done);
            auto rx = ch.receiveForB(take);
            std::vector<float> out;
            ifr.process(std::span<const float>(rx.data(), rx.size()), pos, out);
            pos += take;
            dec.feedAudio(out.data(), out.size());
            dec.processBuffer();
            done += take;
        }
    };
    ch.transmitFromA(std::vector<float>(48000, 0.0f));
    pump(48000);
    std::mt19937_64 rng(seed);
    std::vector<double> published;
    const double df = 48000.0 / static_cast<double>(cfg.fft_size);
    const float lo = ofdm_pilots::carrierFrequencyHzForLogical(cfg, 0) - static_cast<float>(3.0 * df);
    const float hi =
        ofdm_pilots::carrierFrequencyHzForLogical(cfg, cfg.num_carriers - 1) + static_cast<float>(3.0 * df);
    const auto headroom = peak_control::chooseHeadroom(
        protocol::evmDecodeThresholdDb(protocol::coherentRungIndexFor(cfg.modulation, cfg.code_rate)));
    double t = 1.0;
    for (int f = 0; f < frames; ++f) {
        Bytes payload(24);
        for (auto& b : payload) b = static_cast<uint8_t>(rng());
        const auto frame = v2::makeFixedDataFrame("ALPHA", "BRAVO", static_cast<uint16_t>(f + 1), payload,
                                                  cfg.code_rate, cw);
        auto tx = enc.encodeFrame(frame.serialize());
        tx = txf.process(SampleSpan(tx.data(), tx.size()));
        if (peak_control::enabled() && headroom.h_db >= 0.0f) {
            peak_control::apply(tx, headroom.h_db, 48000.0f, lo, hi);
        }
        radio::normalizeTxBurstForHardware(tx, 0.8f);
        dec.setKnownCFO(7.3f);
        dec.expectFullOFDMAnchorOnce();
        dec.announceChirpAnchorOnce();
        ch.transmitFromA(tx);
        pump(tx.size() + 4 * 4800);
        const size_t gap = 300 * 48;
        ch.transmitFromA(std::vector<float>(gap, 0.0f));
        pump(gap);
        while (dec.hasFrame()) (void)dec.getFrame();
        if (t - 1.0 >= kTc && dec.hasLastFadingIndex()) published.push_back(dec.getLastFadingIndex());
        t += static_cast<double>(tx.size() + 4 * 4800 + gap) / 48000.0;
    }
    return published;
}

// A7: the profiled z's null. Frames one coherence time apart, so the k-th frame (k >= 1) is read
// against a profile of exactly k decorrelated frames.
void partA7() {
    std::mt19937 rng(20261211);
    const auto shape = staticShape();
    for (int shaped_channel = 0; shaped_channel <= 1; ++shaped_channel) {
        for (double snr : {0.0, 5.0, 10.0, 20.0}) {
            for (int k_profile : {1, 2, 3, 8}) {
                std::vector<double> z;
                const int trials = 600;
                for (int t = 0; t < trials; ++t) {
                    auto s = session();
                    for (int j = 0; j <= k_profile; ++j) {
                        const auto h = shaped_channel ? shaped(flat(), shape) : flat();
                        bool profiled = false;
                        const fi::Reading r = s.add(observe(h, snr, rng), (kTc + 0.01) * j, &profiled);
                        if (j == k_profile && profiled && r.valid() && r.var > 0.0) z.push_back(r.c / std::sqrt(r.var));
                    }
                }
                double m = 0.0, v = 0.0;
                int over = 0;
                for (double x : z) { m += x; if (x > 3.0) ++over; }
                m /= static_cast<double>(z.size());
                for (double x : z) v += (x - m) * (x - m);
                const double sd = std::sqrt(v / static_cast<double>(z.size() - 1));
                // 600 draws (Gauss above: the same stream on every platform): the mean's standard error
                // ~0.04, the sd's ~0.03-0.05 (the ratio errors' tails are heavier than normal). The
                // profile term is the first-order (delta-method) variance of 1/S_k. Measured over 8 seeds
                // (2026-12-11): where S_k's relative error is small (>= 10 dB per carrier with a profile
                // of >= 3 frames, or 20 dB) the full null, sd 0.91-1.10; at <= 5 dB, where S_k is noisy
                // and its carriers below the noise are left out, it overstates the variance (sd 0.63-0.83
                // at 1-2 frames: conservative - fewer false FADING); with a 1-2 frame profile at 10 dB it
                // leaves an excess, sd up to 1.31 and 13 of 600 above 3 (the GUI's AWGN residual, sd
                // 1.24). Without the term: sd 1.9-2.6, 27-41 of 600 above 3. The exact second order
                // r_P + r_S + 3 r_P r_S - r_S^2 overcorrects (sd 0.16-0.75), so that excess is not the
                // r^2 term (open: BUG-OFDM-Z-HIGH-SNR-FLOOR's slice measures it with the floor).
                // Bounds: every cell |mean| < 0.2, sd < 1.45, at most 3 % above 3 (the unfixed reading:
                // 4.5-7 %); the full null (0.85 < sd < 1.2) where the first order holds.
                const bool first_order_holds = snr >= 20.0 || (snr >= 5.0 && k_profile >= 3);
                const bool ok = z.size() >= 400 && std::fabs(m) < 0.2 && sd < 1.45 &&
                                over <= static_cast<int>(0.03 * static_cast<double>(z.size())) &&
                                (!first_order_holds || (sd > 0.85 && sd < 1.2));
                char what[220];
                std::snprintf(what, sizeof(what),
                              "A7 flat%s, %2.0f dB per carrier, profile of %d frame%s: z mean %+.2f sd %.2f, "
                              "%d of %zu above 3",
                              shaped_channel ? " + static response" : "", snr, k_profile, k_profile > 1 ? "s" : "",
                              m, sd, over, z.size());
                check(ok, what);
            }
        }
    }
}

void partA8() {
    std::printf("A8. the design reading (z_design) against two-path fading and a flat channel\n");
    std::vector<float> freq(kCarriers);
    for (size_t k = 0; k < kCarriers; ++k)
        freq[k] = static_cast<float>(1500.0 + (static_cast<double>(k) - kCarriers / 2.0) * kSpacingHz);
    for (double snr : {5.0, 15.0}) {
        for (int fading = 0; fading <= 1; ++fading) {
            std::mt19937 rng(20261212u + static_cast<unsigned>(snr) * 7u + static_cast<unsigned>(fading));
            double z_sum = 0.0, zd_sum = 0.0, zsd_sum = 0.0;
            int n = 0, missing = 0;
            for (int sess = 0; sess < 60; ++sess) {
                auto s = session();
                for (int j = 0; j <= 5; ++j) {
                    // ITU Good's two paths 0.5 ms apart, independent from frame to frame (frames one
                    // coherence time apart: the design assumes a little correlation, the safe side).
                    const auto h = fading ? twoPath(0.5e-3, rng) : flat();
                    fi::LtsPowers f = observe(h, snr, rng);
                    f.freq_hz = freq;
                    bool profiled = false;
                    const fi::Reading r = s.add(f, (kTc + 0.01) * j, &profiled);
                    if (j == 0 || !profiled || !r.valid() || !(r.var > 0.0)) continue;
                    if (!std::isfinite(r.z_design)) { ++missing; continue; }
                    z_sum += r.c / std::sqrt(r.var);
                    zd_sum += r.z_design;
                    zsd_sum += r.z_design_sd;
                    ++n;
                }
            }
            const double zm = z_sum / std::max(1, n), zdm = zd_sum / std::max(1, n), zsdm = zsd_sum / std::max(1, n);
            char what[200];
            std::snprintf(what, sizeof(what), "A8 %s, %2.0f dB per carrier: z mean %.2f, z_design mean %.2f sd %.2f (%d frames, %d without)",
                          fading ? "two-path" : "flat    ", snr, zm, zdm, zsdm, n, missing);
            // Measured 2026-12-12: flat 5 / 15 dB z -0.05 / 0.03 against designs 1.9 / 19.9; two-path
            // z 0.97 / 16.4 against designs 1.20 / 13.1 (0.81 / 1.26 of it). A fading channel must not read
            // far below its design, or the AWGN test would prove it AWGN: at 0.8 of the design the shortfall
            // over a pool window (~17 frames) is ~4 against an AWGN margin of 3 x 1.1 x sqrt(17) = 13.
            // Watterson ITU Good (scratch, 5-25 dB) read 1.03-1.15 of its design.
            const bool ok = n >= 250 && missing == 0 && zdm > 1.0 && zsdm > 0.0 &&
                            (fading ? (zm >= 0.75 * zdm && zm <= 1.6 * zdm) : std::fabs(zm) < 0.2);
            check(ok, what);
        }
    }
}

void partA8b() {
    // Every frame of a geometry and history reads the same design draws; no carrier frequencies, no design.
    std::mt19937 rng(7);
    std::vector<float> freq(kCarriers);
    for (size_t k = 0; k < kCarriers; ++k)
        freq[k] = static_cast<float>(1500.0 + (static_cast<double>(k) - kCarriers / 2.0) * kSpacingHz);
    const auto f0 = observe(flat(), 12.0, rng);
    auto f1 = observe(flat(), 12.0, rng);
    f1.freq_hz = freq;
    auto a = session(), b = session();
    a.add(f0, 0.0);
    b.add(f0, 0.0);
    const fi::Reading ra = a.add(f1, kTc + 0.01), rb = b.add(f1, kTc + 0.01);
    check(std::isfinite(ra.z_design) && ra.z_design == rb.z_design && ra.z_design_sd == rb.z_design_sd,
          "A8 the design reading is deterministic (the same frame and history read the same draws)");
    auto c = session();
    c.add(f0, 0.0);
    const fi::Reading rc = c.add(f0, kTc + 0.01);
    check(rc.valid() && !std::isfinite(rc.z_design), "A8 a frame without carrier frequencies has no design");
}

void partB() {
    std::printf("B. production receiver, TX filter + 300-2700 Hz IF filter, CFO 7.3 Hz\n");
    const Session cases[] = {
        {occ::ChannelType::AWGN, "AWGN", 5.0f},
        {occ::ChannelType::AWGN, "AWGN", 20.0f},
        {occ::ChannelType::GOOD, "ITU Good", 20.0f},
        {occ::ChannelType::MODERATE, "ITU Moderate", 20.0f},
    };
    for (const auto& c : cases) {
        std::vector<double> v;
        for (uint64_t seed : {11ull, 12ull}) {
            const auto s = runSession(c, seed, 9);
            v.insert(v.end(), s.begin(), s.end());
        }
        const double med = quantile(v, 0.5);
        const bool fading = c.channel != occ::ChannelType::AWGN;
        char what[200];
        std::snprintf(what, sizeof(what), "B %-12s %4.0f dB: median published index %.3f over %zu frames (%s %.3f)",
                      c.name, c.snr_db, med, v.size(), fading ? ">=" : "<", kAwgnMax);
        check(v.size() >= 6 && (fading ? med >= kAwgnMax : med < kAwgnMax), what);
    }
}

}  // namespace

int main() {
    setLogLevel(LogLevel::ERROR);
    std::printf("=== OFDM fading index (INV-OFDM-FADING-INDEX-001) ===\n");
    partA();
    partA7();
    partA8();
    partA8b();
    partB();
    if (g_failures) {
        std::printf("FAIL: %d check(s)\n", g_failures);
        return 1;
    }
    std::printf("PASS\n");
    return 0;
}

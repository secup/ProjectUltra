// Peak control (include/ultra/peak_control.hpp, docs/PEAK_CONTROL_DESIGN_2026_11_21.md).
//
// 1. The headroom choice is derived from the rung's threshold: it never decreases as the threshold
//    rises (a denser constellation needs a cleaner waveform), and every rung gets a positive gain.
// 2. The cross-rung threshold carry and the EVM prediction are inverses, and the identity carry
//    (a == b) returns the threshold unchanged.
// 3. The clipper on a real production burst (ModemEngine::transmitBurst): the crest factor falls to
//    within 1 dB of the measured curve's level, the T/R silence stays exact zeros, and the energy
//    outside the pass band is gone.

#include "gui/modem/modem_engine.hpp"
#include "ofdm/pilot_pattern.hpp"
#include "protocol/evm_rate_selector.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/waveform_selection.hpp"
#include "ultra/peak_control.hpp"

#include <cmath>
#include <cstdlib>
#include "env_compat.hpp"
#include <complex>
#include <cstdio>
#include <random>
#include <vector>

using namespace ultra;
namespace pc = ultra::peak_control;

static int g_fail = 0;
static void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) ++g_fail;
}

int main() {
    // Part 3 needs an unclipped production burst to clip by hand; peak control is on by default.
    setenv("ULTRA_PEAK_CONTROL", "0", 1);
    // 1. headroom monotone in the threshold, gain positive for every rung
    float prev_h = -1.0f;
    bool monotone = true, positive = true;
    for (uint8_t r = protocol::kRungIdxQpskR14; r < protocol::kRungIdxCount; ++r) {
        const float eta = protocol::evmDecodeThresholdDb(r);
        const auto c = pc::chooseHeadroom(eta);
        std::printf("  rung %u eta %.2f -> h %.0f dB, gain %+.2f dB, D %.1f dB\n", r, eta, c.h_db,
                    c.gain_db, c.sdr_db);
        if (c.h_db < prev_h) monotone = false;
        if (!(c.gain_db > 0.0f)) positive = false;
        prev_h = c.h_db;
    }
    check(monotone, "headroom never decreases with the rung's threshold");
    check(positive, "every wideband rung gets a positive predicted gain");

    // 2. carry and prediction are inverses; identity carry is exact
    bool inverse = true, identity = true;
    for (uint8_t a = protocol::kRungIdxQpskR14; a < protocol::kRungIdxCount; ++a) {
        for (uint8_t b = protocol::kRungIdxQpskR14; b < protocol::kRungIdxCount; ++b) {
            const auto ca = pc::chooseHeadroom(protocol::evmDecodeThresholdDb(a));
            const auto cb = pc::chooseHeadroom(protocol::evmDecodeThresholdDb(b));
            const float eta_b = protocol::evmDecodeThresholdDb(b);
            const float on_a = pc::thresholdOnFramesOfRungDb(eta_b, ca, cb);
            if (on_a >= 99.0f) continue;
            const float back = pc::predictEvmAcrossRungsDb(on_a, ca, cb);
            if (std::fabs(back - eta_b) > 1e-3f) inverse = false;
            if (a == b && std::fabs(on_a - eta_b) > 1e-3f) identity = false;
        }
    }
    check(inverse, "predictEvmAcrossRungsDb inverts thresholdOnFramesOfRungDb (1e-3 dB)");
    check(identity, "carry onto the same rung returns the threshold unchanged");
    // A hard-clipped QPSK R1/2 frame (h=1, D=12.85) reads at most its own distortion floor, so the
    // 16QAM R2/3 threshold (11.75 on 16QAM's own frames, h=4: G 5.54, D 18.45) maps BELOW it on QPSK
    // frames: thermal needed at 16QAM 1/(1/11.75dB - 1/18.45dB) = 12.79 dB, +1.30 dB power
    // difference = 14.09 dB at QPSK, read through QPSK's floor = 10.42 dB (hand calculation).
    {
        const auto q = pc::chooseHeadroom(protocol::evmDecodeThresholdDb(protocol::kRungIdxQpskR12));
        const auto m = pc::chooseHeadroom(protocol::evmDecodeThresholdDb(protocol::kRungIdxQam16R23));
        const float eta = protocol::evmDecodeThresholdDb(protocol::kRungIdxQam16R23);
        const float on_q = pc::thresholdOnFramesOfRungDb(eta, q, m);
        std::printf("  16QAM R2/3 threshold %.2f dB on its own frames, %.2f dB on QPSK R1/2 frames\n",
                    eta, on_q);
        check(std::fabs(on_q - 10.42f) < 0.05f && on_q < q.sdr_db,
              "16QAM R2/3 threshold on QPSK R1/2 frames = 10.42 dB, below QPSK's clip floor");
    }

    // MC-DPSK: thresholds moved into the tones' bands (8 x 2 x 46.875 Hz = 750 Hz of the in-band noise
    // bandwidth B = 2606.1 Hz: +5.41 dB; with 3000 Hz until 2026-12-10, 0.61 dB higher, same h),
    // and both constellations take the hardest clip (their thresholds sit ~10 dB under the floor D)
    {
        const float tb = pc::mcDpskToneBandThresholdDb(false, 8, 1024);
        const float tq = pc::mcDpskToneBandThresholdDb(true, 8, 1024);
        const auto cb = pc::chooseHeadroomOnCurve(pc::mcDpsk8x1024Curve(), tb);
        const auto cq = pc::chooseHeadroomOnCurve(pc::mcDpsk8x1024Curve(), tq);
        std::printf("  MC-DPSK DBPSK eta %.2f -> h %.0f (%+.2f dB), DQPSK eta %.2f -> h %.0f (%+.2f dB)\n",
                    tb, cb.h_db, cb.gain_db, tq, cq.h_db, cq.gain_db);
        check(std::fabs(tb - (-0.59f)) < 0.01f && std::fabs(tq - 1.91f) < 0.01f,
              "MC-DPSK tone-band thresholds -0.59 / 1.91 dB");
        check(cb.h_db == 0.0f && cq.h_db == 0.0f && cb.gain_db > 4.5f && cq.gain_db > 4.5f,
              "MC-DPSK DBPSK and DQPSK clip at h=0 for more than 4.5 dB");
    }

    // 3. a real burst through the clipper
    gui::ModemEngine tx;
    tx.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
    tx.setMcDpskSessionAddresses(protocol::v2::hashCallsign("ALPHA"), protocol::v2::hashCallsign("BRAVO"));
    const int cw = tx.getFixedFrameCodewords();
    const size_t cap = protocol::v2::getFixedFramePayloadCapacity(CodeRate::R1_2, cw);
    std::mt19937 rng(7);
    std::vector<Bytes> frames;
    for (int f = 0; f < 4; ++f) {
        Bytes p(cap);
        for (auto& b : p) b = static_cast<uint8_t>(rng());
        frames.push_back(protocol::v2::makeFixedDataFrame("ALPHA", "BRAVO", uint16_t(f + 1), p,
                                                         CodeRate::R1_2, cw).serialize());
    }
    // Knob off in the test: unclipped. The third burst: a session's first two carry the chirp anchor,
    // which since 2026-12-10 goes out at the burst peak (INV-TX-CLIP-REFERENCE-001) and would set the
    // crest measured here; the clip is referenced to the OFDM symbols alone.
    tx.transmitBurst(frames, 0);
    tx.transmitBurst(frames, 1);
    std::vector<float> burst = tx.transmitBurst(frames, 2);
    check(!burst.empty(), "production burst built");
    size_t lead = 0;
    while (lead < burst.size() && burst[lead] == 0.0f) ++lead;
    const auto& cfg = tx.getConfig();
    const float df = float(cfg.sample_rate) / float(cfg.fft_size);
    const float lo = ofdm_pilots::carrierFrequencyHzForLogical(cfg, 0) - 3 * df;
    const float hi = ofdm_pilots::carrierFrequencyHzForLogical(cfg, cfg.num_carriers - 1) + 3 * df;
    const auto choice = pc::chooseHeadroom(protocol::evmDecodeThresholdDb(protocol::kRungIdxQpskR12));
    const auto r = pc::apply(burst, choice.h_db, float(cfg.sample_rate), lo, hi);
    std::printf("  QPSK R1/2 burst: h %.0f dB, crest %.2f -> %.2f dB\n", choice.h_db, r.pre_crest_db,
                r.post_crest_db);
    check(r.applied, "clipper applied");
    check(r.pre_crest_db > 8.0f, "unclipped burst crest is the measured ~10 dB");
    check(r.post_crest_db < choice.h_db + 3.0f, "clipped crest within 3 dB of the headroom (regrowth)");
    check(r.pre_crest_db - r.post_crest_db > 5.0f, "clip removes more than 5 dB of crest at h=1");
    bool silent = true;
    for (size_t i = 0; i < lead; ++i) silent = silent && burst[i] == 0.0f;
    check(silent, "T/R lead-in silence stays exact zeros");
    // energy outside the band (DFT of the active span, one-sided)
    {
        size_t e = burst.size();
        while (e > lead && burst[e - 1] == 0.0f) --e;
        const size_t n = e - lead;
        double in = 0, out = 0;
        const size_t N = 1 << 14;  // a 16k-sample slice from the middle
        const size_t s0 = lead + n / 2 - N / 2;
        for (size_t k = 1; k < N / 2; k += 3) {
            std::complex<double> acc(0, 0);
            for (size_t i = 0; i < N; ++i)
                acc += double(burst[s0 + i]) * std::polar(1.0, -2.0 * M_PI * double(k * i) / double(N));
            const double f = double(cfg.sample_rate) * double(k) / double(N);
            ((f >= lo - 50 && f <= hi + 50) ? in : out) += std::norm(acc);
        }
        const double ratio_db = 10 * std::log10(out / in);
        std::printf("  out-of-band / in-band energy %.1f dB\n", ratio_db);
        check(ratio_db < -30.0, "clipped burst stays inside its band (< -30 dB outside)");
    }
    // Designed silence inside a burst (MC-DPSK's inter-chirp gap: the receiver's noise reference)
    // stays exact zeros through the clipper.
    {
        std::vector<float> x(48000, 0.0f);
        std::mt19937 g(3);
        std::normal_distribution<float> n(0.0f, 0.1f);
        for (size_t i = 2000; i < 20000; ++i) x[i] = n(g);
        for (size_t i = 24000; i < 44000; ++i) x[i] = n(g);  // 4000-sample gap between
        const auto rr = pc::apply(x, 0.0f, 48000.0f, 250.0f, 2750.0f);
        bool gap_silent = true;
        for (size_t i = 20000; i < 24000; ++i) gap_silent = gap_silent && x[i] == 0.0f;
        check(rr.applied && gap_silent, "an internal silent gap stays exact zeros");
    }
    // A training pair the receiver takes as its reference (INV-TX-LTS-UNCLIPPED-001): through the
    // clip each copy is clipped and catches the band limit's ringing from different neighbours, so
    // without care the two differ and neither is what the modulator made; declared unclipped they
    // leave the clip as the input had them (an exact repeat, a marker pair negated), and the band
    // stays clean.
    {
        constexpr size_t kSym = 1120, kBody = 1024, kCp = kSym - kBody;
        auto bandNoise = [](size_t n, uint32_t seed) {
            std::vector<float> v(n, 0.0f);
            std::mt19937 gg(seed);
            std::uniform_real_distribution<float> ph(0.0f, 2.0f * float(M_PI));
            for (int k = 7; k <= 60; ++k) {  // tones on the 46.875 Hz grid, 328-2813 Hz
                const float f = 46.875f * float(k), p0 = ph(gg);
                for (size_t i = 0; i < n; ++i) v[i] += 0.05f * std::cos(2.0f * float(M_PI) * f * float(i) / 48000.0f + p0);
            }
            return v;
        };
        for (float sign : {1.0f, -1.0f}) {
            const auto before = bandNoise(20000, 11), block = bandNoise(kSym, 12), after = bandNoise(20000, 13);
            std::vector<float> x(4000, 0.0f);
            x.insert(x.end(), before.begin(), before.end());
            const size_t src = x.size();
            x.insert(x.end(), block.begin(), block.end());
            for (float v : block) x.push_back(sign * v);
            x.insert(x.end(), after.begin(), after.end());
            x.insert(x.end(), 4000, 0.0f);
            auto pairSdr = [&](const std::vector<float>& y) {
                double e = 0, d = 0;
                for (size_t i = kCp; i < kSym; ++i) {
                    e += double(y[src + i]) * y[src + i];
                    const double diff = double(y[src + i]) - sign * double(y[src + kSym + i]);
                    d += diff * diff;
                }
                return 10.0 * std::log10(e / std::max(d, 1e-30));
            };
            auto plain = x;
            pc::apply(plain, 1.0f, 48000.0f, 250.0f, 2750.0f);
            auto rep = x;
            const std::vector<pc::SampleRange> spans = {{src, src + 2 * kSym}};
            const auto rr = pc::apply(rep, 1.0f, 48000.0f, 250.0f, 2750.0f, {}, spans);
            const double sdr_plain = pairSdr(plain), sdr_rep = pairSdr(rep);
            // The declared span against the input, up to its level (matched to the clipped samples').
            double xy = 0, xx = 0;
            for (size_t i = 0; i < 2 * kSym; ++i) {
                xy += double(x[src + i]) * rep[src + i];
                xx += double(x[src + i]) * x[src + i];
            }
            const double gain = xy / std::max(xx, 1e-30);
            double e_in = 0, d_in = 0;
            for (size_t i = 0; i < 2 * kSym; ++i) {
                e_in += gain * gain * double(x[src + i]) * x[src + i];
                d_in += (double(rep[src + i]) - gain * x[src + i]) * (double(rep[src + i]) - gain * x[src + i]);
            }
            const double sdr_input = 10.0 * std::log10(e_in / std::max(d_in, 1e-30));
            std::printf("  LTS-like pair (%s): pair SDR %.1f dB through the clip, %.1f dB declared; declared vs input %.1f dB\n",
                        sign > 0 ? "repeated" : "negated", sdr_plain, sdr_rep, sdr_input);
            check(rr.applied && sdr_rep > 60.0, "a declared training pair leaves the clip an exact repeat");
            check(sdr_input > 60.0, "a declared training pair leaves the clip as the input had it (up to its level)");
            check(sdr_plain < sdr_rep, "(the undeclared pair does not: the test sees the clip's difference)");
            // The declared span leaves with its own edges - here the abrupt starts of independent tone
            // blocks, as raw as an OFDM symbol boundary - so the band is judged against the input's:
            // the clip adds nothing outside it (Welch, Hann 4096, so the tones' own leakage stays put).
            auto oobDb = [&](const std::vector<float>& y) {
                constexpr size_t W = 4096;
                double in = 0, out = 0;
                for (size_t s0 = 4000; s0 + W <= y.size() - 4000; s0 += W / 2) {
                    for (size_t k = 1; k < W / 2; k += 2) {
                        std::complex<double> acc(0, 0);
                        for (size_t i = 0; i < W; ++i) {
                            const double w = 0.5 - 0.5 * std::cos(2.0 * M_PI * double(i) / double(W));
                            acc += w * double(y[s0 + i]) * std::polar(1.0, -2.0 * M_PI * double(k * i) / double(W));
                        }
                        const double f = 48000.0 * double(k) / double(W);
                        ((f >= 200.0 && f <= 2800.0) ? in : out) += std::norm(acc);
                    }
                }
                return 10 * std::log10(out / in);
            };
            const double oob_plain = oobDb(plain), oob_rep = oobDb(rep), oob_in = oobDb(x);
            std::printf("    out-of-band / in-band %.1f dB declared, %.1f dB plain, %.1f dB the input\n", oob_rep,
                        oob_plain, oob_in);
            check(oob_rep < oob_in, "the declared pair adds nothing outside the band to the input's own edges");
        }
    }
    std::printf("%s\n", g_fail ? "FAILED" : "ALL PASSED");
    return g_fail ? 1 : 0;
}

// test_snr_truth_ofdm.cpp - every SNR the receiver publishes for an OFDM frame, against the truth
// (phase B of the SNR truth certification; phase A, MC-DPSK, is test_snr_truth.cpp).
//
// The truth: a connected session's data burst (descriptor + members) is rendered by ModemEngine's
// transmitBurst (the production TX chain: peak control per rung, the TX filter) and scaled to the
// radio's peak (radio::normalizeTxBurstForHardware); white noise of known density is added here. Spans
// are located on the CLEAN signal: every frame opens with its two-symbol LTS, found by normalized
// correlation with the modulator's own LTS; a frame's data runs from its LTS's end to the next
// frame's LTS.
//
// Estimates and their truths:
//   E7 LTS meter  the in-band SNR the protocol reads at a group's delivery
//                 (ModemEngine::getLastOFDMBroadbandSNR: the last member's LTS,
//                 channel_equalizer_lts.cpp). Truth: the clean LTS's in-band power (reference
//                 FIR) over the noise's, both over the LTS symbols' BODIES (the meter's FFT windows;
//                 the fixed LTS sequence's CP carries less than its body's power, bodiesMean). Also printed: the data span's in-band
//                 truth, and the LTS per-cell truth times the meter's own conversion Nc*df/B.
//   E8 EVM        each member's decision-directed EVM SNR (getLastGroupEvmSnrFrames), a per-cell
//                 reading; mapped to a true per-cell SNR by effective_snr::trueSnrAtReadingDb (the
//                 decision model, dd_evm_model.hpp). Truth: the data span's per-cell SNR, signal
//                 power over noise power summed over every occupied carrier's band (each carrier
//                 df = fs/N wide, measured by a windowed periodogram of the clean signal and of the
//                 noise over the span) - the cell's Es/N0.
//   E9 carriers   each member's per-carrier readings (getLastGroupFrameCarriers): each mapped through
//                 the decision model against that carrier's own truth, and the frame's MI-effective
//                 SNR at its own constellation against the effective SNR of the per-carrier truths.
// A BURST_HEADER descriptor that reaches the decode observer is scored the same way on its own spans.
//
// TX modes: run as is (peak control on, production) and with ULTRA_PEAK_CONTROL=0 (CTest
// SnrTruthOfdmLinearTx): the clip's distortion counts as signal in every truth here, so a
// reading that tracks truth with the clip off but not with it on is reading SNDR, not SNR.
//
// The TX level part renders each rung's warm burst noise-free and prints its LTS-over-data level,
// its data level against a constant envelope at the same peak, and its typical in-band level under a
// DBPSK CONNECT's (the crest table's definition, ultra/tx_level.hpp) beside the rung catalog's tx_crest_below_handshake_db.

#include "truth_judge.hpp"
#include "gui/modem/modem_engine.hpp"
#include "ofdm/effective_snr.hpp"
#include "protocol/evm_rate_selector.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/waveform_selection.hpp"
#include "protocol/rung_catalog.hpp"
#include "ultra/dsp.hpp"
#include "ultra/in_band.hpp"
#include "ultra/control_profile.hpp"
#include "ultra/logging.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "ultra/ofdm.hpp"
#include "ultra/peak_control.hpp"
#include "phy/core/snr_scale.hpp"
#include "ota_channel_core/models.hpp"
#include "ultra/tx_burst_normalization.hpp"
#include "ultra/tx_level.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <random>
#include <string>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;
using protocol::WaveformMode;

namespace {

constexpr const char* kLocal = "VE2ABC";
constexpr const char* kPeer = "W1AW";
constexpr float kRadioPeak = 0.8f;
constexpr float kReferenceRms = 0.3048f;  // the modem reference in-band RMS
// 2 s of noise before the burst: the receiver's noise floor (SpectralCarrierSense, 1.4 s of history
// before its first floor) is learned when the burst arrives, as in a session, so each frame's
// power-ratio reading over it is scored (snr_scale::ofdmChannel).
constexpr size_t kLeadSamples = 96000;
constexpr size_t kTailSamples = 240000;
constexpr size_t kFirDelay = (in_band::kTaps - 1) / 2;
// Data frames per burst (a 500 Hz burst is two frames); TRUTH_MEMBERS for the level part's
// burst-length check (a wideband burst carries up to 16).
const int kMembers = std::getenv("TRUTH_MEMBERS") ? std::atoi(std::getenv("TRUTH_MEMBERS")) : 2;

int failures = 0;
void check(bool ok, const std::string& what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what.c_str());
    if (!ok) ++failures;
}

double db(double ratio) { return 10.0 * std::log10(ratio); }

std::vector<double> inBandSquares(const std::vector<float>& x) {
    FIRFilter f = in_band::filter();
    std::vector<double> out(x.size());
    for (size_t i = 0; i < x.size(); ++i) {
        const double y = f.process(x[i]);
        out[i] = y * y;
    }
    return out;
}

double spanMean(const std::vector<double>& sq, size_t b, size_t e) {
    b += kFirDelay;
    e = std::min(e + kFirDelay, sq.size());
    if (e <= b) return 0.0;
    double s = 0.0;
    for (size_t i = b; i < e; ++i) s += sq[i];
    return s / static_cast<double>(e - b);
}

struct Span {
    size_t begin = 0, end = 0;
    bool valid() const { return end > begin; }
};

// TRUTH_CHANNEL=good|moderate|poor: the burst crosses an ITU-R F.1487 Watterson channel (its own
// noise and CFO off: the test adds its noise after it) before the noise. A span's truths then carry the
// fade the span saw: its received power is the faded signal's.
const char* truthChannel() {
    const char* e = std::getenv("TRUTH_CHANNEL");
    return (e != nullptr && *e != '\0') ? e : nullptr;
}

struct Air {
    std::vector<float> clean, faded, noise, heard;
    std::vector<double> clean_sq, faded_sq, noise_sq, heard_sq;
    // The span's received signal power (the faded signal's; the clean one's on a static channel).
    double f(const Span& sp) const { return faded_sq.empty() ? s(sp) : spanMean(faded_sq, sp.begin, sp.end); }
    // The fade the span saw, dB (0 on a static channel).
    double fadeDb(const Span& sp) const { return faded_sq.empty() ? 0.0 : db(f(sp) / s(sp)); }
    double s(const Span& sp) const { return spanMean(clean_sq, sp.begin, sp.end); }
    double n(const Span& sp) const { return spanMean(noise_sq, sp.begin, sp.end); }
    double trueSnrDb(const Span& sp) const { return db(f(sp) / n(sp)); }
};

Air onAir(std::vector<float> burst, float noise_db, std::mt19937& rng) {
    radio::normalizeTxBurstForHardware(burst, kRadioPeak);
    Air a;
    a.clean.assign(kLeadSamples, 0.0f);
    a.clean.insert(a.clean.end(), burst.begin(), burst.end());
    a.clean.insert(a.clean.end(), kTailSamples, 0.0f);
    const double frac = in_band::noiseBandwidthHz() / 24000.0;
    const double rms = kReferenceRms * std::pow(10.0, noise_db / 20.0);
    std::normal_distribution<float> g(0.0f, static_cast<float>(rms / std::sqrt(frac)));
    a.noise.resize(a.clean.size());
    for (float& v : a.noise) v = g(rng);
    const std::vector<float>* rx = &a.clean;
    if (const char* ch = truthChannel()) {
        namespace f1487 = ota_channel_core::itu_r_f1487;
        const std::string name(ch);
        auto cfg = name == "moderate" ? f1487::moderate() : name == "poor" ? f1487::poor() : f1487::good();
        cfg.noise_enabled = false;
        cfg.cfo_enabled = false;
        ota_channel_core::WattersonChannel w(cfg, rng());
        // The model's output lags its input by latencySamples() (18.7 ms): run the input's length
        // plus that through it and drop the lead, so sample i of the faded signal is the clean
        // signal's sample i through the channel, and every span located on the clean signal
        // measures the faded power it carried (not 18.7 ms earlier, BUG-TRUTH-FADED-SPAN-LAG).
        const size_t lag = w.latencySamples();
        std::vector<float> in(a.clean);
        in.resize(a.clean.size() + lag, 0.0f);
        a.faded = w.process(std::span<const float>(in));
        a.faded.erase(a.faded.begin(), a.faded.begin() + static_cast<std::ptrdiff_t>(std::min(lag, a.faded.size())));
        a.faded.resize(a.clean.size(), 0.0f);
        a.faded_sq = inBandSquares(a.faded);
        rx = &a.faded;
    }
    a.heard.resize(a.clean.size());
    for (size_t i = 0; i < a.clean.size(); ++i) a.heard[i] = (*rx)[i] + a.noise[i];
    a.clean_sq = inBandSquares(a.clean);
    a.noise_sq = inBandSquares(a.noise);
    a.heard_sq = inBandSquares(a.heard);
    return a;
}

Span activeSpan(const std::vector<float>& clean) {
    Span s;
    const float thr = 1e-4f * kRadioPeak;
    for (size_t i = 0; i < clean.size(); ++i) {
        if (std::fabs(clean[i]) > thr) {
            s.begin = i;
            break;
        }
    }
    for (size_t i = clean.size(); i-- > 0;) {
        if (std::fabs(clean[i]) > thr) {
            s.end = i + 1;
            break;
        }
    }
    return s;
}

// ----------------------------------------------------------------------------------------------
// OFDM geometry: the LTS waveform and the occupied carriers of the transmitter's config.

// One LTS reference: the two-symbol training as the modulator generates it for a config, and its
// Hilbert transform (the same LTS at a 90-degree carrier phase).
struct LtsRef {
    Samples i;
    std::vector<float> q;
    double energy = 0.0;
};
LtsRef makeRef(Samples lts) {
    LtsRef r;
    r.i = std::move(lts);
    size_t nfft = 1;
    while (nfft < 2 * r.i.size()) nfft <<= 1;
    std::vector<Complex> x(nfft, Complex(0.0f, 0.0f)), X(nfft), y(nfft);
    for (size_t k = 0; k < r.i.size(); ++k) x[k] = Complex(r.i[k], 0.0f);
    FFT fft(nfft);
    fft.forward(x.data(), X.data());
    for (size_t k = 1; k < nfft / 2; ++k) X[k] *= 2.0f;
    for (size_t k = nfft / 2 + 1; k < nfft; ++k) X[k] = Complex(0.0f, 0.0f);
    fft.inverse(X.data(), y.data());
    r.q.resize(r.i.size());
    for (size_t k = 0; k < r.i.size(); ++k) r.q[k] = y[k].imag();
    for (float v : r.i) r.energy += static_cast<double>(v) * v;
    return r;
}

// The LTS of a config at (mod, rate): its data carriers (the ZC sequence) follow the pilot grid,
// which follows the rung (OFDMChirpWaveform::configure), so the 1-CW QPSK R1/4 descriptor's LTS is
// not a data frame's.
Samples ltsFor(ModemConfig cfg, Modulation mod, CodeRate rate) {
    cfg.modulation = mod;
    cfg.code_rate = rate;
    cfg.use_pilots = true;
    cfg.pilot_spacing = ofdm_link_adaptation::recommendedPilotSpacing(mod, rate);
    OFDMModulator m(cfg);
    return m.generateTrainingSymbols(2);
}

enum class LtsKind { Data, GroupStart, Descriptor };

struct OfdmGeom {
    ModemConfig cfg;
    size_t L = 0;               // the two-symbol LTS length
    size_t sym = 0;             // one symbol with its CP
    std::vector<LtsRef> refs;   // [Data, GroupStart (first symbol negated), Descriptor]
    std::vector<int> bins;      // occupied FFT bins, ascending (the order of a frame's carriers)
    std::vector<double> freqs;  // their audio frequencies (Hz)
    double df = 0.0;            // carrier spacing fs/N
    size_t data_symbols = 0;    // a data frame's symbols (cw x 648 bits)
    size_t desc_symbols = 0;    // the descriptor's (one QPSK R1/4 codeword)
};

// An LTS span's powers over its symbol BODIES (the FFT windows, CPs left out): what the LTS meter
// measures. The LTS is one fixed sequence, so its envelope over a symbol is fixed too, and its CP (the
// body's last samples) need not carry the body's mean power: wideband the CP runs ~6 dB under it and
// the CP-inclusive span sits 0.30 dB under the bodies (data symbols, random, show no difference;
// 2026-12-11). The span levels and the meter's truths are defined on the bodies.
double bodiesMean(const std::vector<double>& sq, const Span& sp, const OfdmGeom& g) {
    const size_t n = g.cfg.fft_size, cp = g.sym - n;
    const size_t nsym = (sp.end - sp.begin) / g.sym;
    double s = 0.0, cnt = 0.0;
    for (size_t q = 0; q < nsym; ++q) {
        const size_t b = sp.begin + q * g.sym + cp;
        s += spanMean(sq, b, b + n) * static_cast<double>(n);
        cnt += static_cast<double>(n);
    }
    return cnt > 0.0 ? s / cnt : spanMean(sq, sp.begin, sp.end);
}
double ltsS(const Air& a, const Span& sp, const OfdmGeom& g) { return bodiesMean(a.clean_sq, sp, g); }
double ltsF(const Air& a, const Span& sp, const OfdmGeom& g) {
    return a.faded_sq.empty() ? ltsS(a, sp, g) : bodiesMean(a.faded_sq, sp, g);
}
double ltsN(const Air& a, const Span& sp, const OfdmGeom& g) { return bodiesMean(a.noise_sq, sp, g); }
double ltsTrueSnrDb(const Air& a, const Span& sp, const OfdmGeom& g) { return db(ltsF(a, sp, g) / ltsN(a, sp, g)); }
double ltsFadeDb(const Air& a, const Span& sp, const OfdmGeom& g) {
    return a.faded_sq.empty() ? 0.0 : db(ltsF(a, sp, g) / ltsS(a, sp, g));
}

OfdmGeom ofdmGeometry(const ModemConfig& cfg, Modulation mod, CodeRate rate, int cw) {
    OfdmGeom g;
    g.cfg = cfg;
    g.sym = static_cast<size_t>(cfg.fft_size + cfg.getCyclicPrefix());
    Samples data_lts = ltsFor(cfg, mod, rate);
    g.L = data_lts.size();
    Samples marker = data_lts;
    for (size_t k = 0; k < g.sym && k < marker.size(); ++k) marker[k] = -marker[k];
    g.refs.push_back(makeRef(data_lts));
    g.refs.push_back(makeRef(marker));
    g.refs.push_back(makeRef(ltsFor(cfg, control_profile::kOfdm.modulation, control_profile::kOfdm.rate)));
    const int n = static_cast<int>(cfg.fft_size);
    const int nc = static_cast<int>(cfg.num_carriers);
    g.df = static_cast<double>(cfg.sample_rate) / n;
    for (int k = -(nc / 2); k <= (nc + 1) / 2; ++k) {
        if (k == 0) continue;
        g.bins.push_back((k + n) % n);
    }
    std::sort(g.bins.begin(), g.bins.end());
    for (int b : g.bins) {
        const int k = b <= n / 2 ? b : b - n;
        g.freqs.push_back(static_cast<double>(cfg.center_freq) + k * g.df);
    }
    auto symbols = [&](Modulation m, CodeRate r, int codewords) {
        const int bits = ofdm_link_adaptation::bitsPerOFDMSymbol(
            nc, true, ofdm_link_adaptation::recommendedPilotSpacing(m, r), m);
        return static_cast<size_t>((codewords * 648 + bits - 1) / bits);
    };
    g.data_symbols = symbols(mod, rate, cw);
    g.desc_symbols = symbols(control_profile::kOfdm.modulation, control_profile::kOfdm.rate, 1);
    return g;
}

// Every LTS on the clean signal: the best of the three references' normalized (quadrature)
// correlations above 0.8, one per local maximum (coarse stride 4, refined to the sample).
struct LtsHit {
    size_t pos = 0;
    LtsKind kind = LtsKind::Data;
    double corr = 0.0;
};
std::vector<LtsHit> locateLtsAll(const Air& a, const OfdmGeom& g, const Span& act) {
    const size_t L = g.L;
    auto corr = [&](size_t off, size_t& which) {
        double e = 0.0;
        for (size_t k = 0; k < L; ++k) e += static_cast<double>(a.clean[off + k]) * a.clean[off + k];
        double best = 0.0;
        for (size_t r = 0; r < g.refs.size(); ++r) {
            double c = 0.0, cq = 0.0;
            for (size_t k = 0; k < L; ++k) {
                const double x = a.clean[off + k];
                c += x * g.refs[r].i[k];
                cq += x * g.refs[r].q[k];
            }
            const double nc = e > 0.0 ? std::sqrt(c * c + cq * cq) / std::sqrt(e * g.refs[r].energy) : 0.0;
            if (nc > best) {
                best = nc;
                which = r;
            }
        }
        return best;
    };
    std::vector<LtsHit> out;
    if (act.end < L + act.begin) return out;
    const size_t last = act.end - L;
    size_t off = act.begin;
    while (off <= last) {
        size_t which = 0;
        const double c = corr(off, which);
        if (c > 0.8) {
            LtsHit best{off, static_cast<LtsKind>(which), c};
            const size_t hi = std::min(last, off + 8);
            for (size_t o = off > 8 ? off - 8 : 0; o <= hi; ++o) {
                size_t w = 0;
                const double co = corr(o, w);
                if (co > best.corr) best = {o, static_cast<LtsKind>(w), co};
            }
            // Then climb to the peak: the correlation's main lobe is ~fs / B wide (96 samples at
            // 500 Hz), so the first offset over 0.8 can sit more than 8 samples before it.
            for (bool moved = true; moved;) {
                moved = false;
                for (const size_t o : {best.pos + 1, best.pos > 0 ? best.pos - 1 : best.pos}) {
                    if (o > last || o == best.pos) continue;
                    size_t w = 0;
                    const double co = corr(o, w);
                    if (co > best.corr) {
                        best = {o, static_cast<LtsKind>(w), co};
                        moved = true;
                        break;
                    }
                }
            }
            // Past a match, the next is at least one LTS later.
            if (out.empty() || best.pos >= out.back().pos + L) out.push_back(best);
            off = best.pos + L;
            continue;
        }
        off += 4;
    }
    if (std::getenv("TRUTH_DEBUG_LTS")) {
        for (const auto& h : out) {
            std::printf("    lts %s at %zu corr %.3f (active %zu..%zu)\n",
                        h.kind == LtsKind::Data ? "data" : h.kind == LtsKind::GroupStart ? "group" : "desc",
                        h.pos, h.corr, act.begin, act.end);
        }
    }
    return out;
}

// Each occupied carrier's cell power summed over the OFDM symbols of a span: the symbol-aligned
// N-point FFT of every symbol's window after its CP - the cells exactly as a receiver's FFT sees
// them (orthogonal, no leakage). The carriers sit on the real FFT's bins round(f / df). A cell of
// power |X|^2 carries 2|X|^2/N^2 of signal power per sample (one-sided real tone).
std::vector<double> cellPowers(const std::vector<float>& x, const Span& sp, const OfdmGeom& g) {
    const size_t n = g.cfg.fft_size;
    const size_t cp = g.sym - n;
    const size_t nsym = (sp.end - sp.begin) / g.sym;
    FFT fft(n);
    std::vector<float> in(n);
    std::vector<Complex> spec(n / 2 + 1);
    std::vector<double> out(g.freqs.size(), 0.0);
    for (size_t i = 0; i < nsym; ++i) {
        const size_t w = sp.begin + i * g.sym + cp;
        for (size_t k = 0; k < n; ++k) in[k] = x[w + k];
        fft.forwardReal(in.data(), spec.data());
        for (size_t c = 0; c < g.freqs.size(); ++c) {
            const size_t bin = static_cast<size_t>(std::lround(g.freqs[c] / g.df));
            out[c] += std::norm(spec[bin]);
        }
    }
    return out;
}

struct CellTruth {
    std::vector<double> carrier_db;  // per carrier: its cells' signal power over noise power
    double pooled_db = NAN;          // sum signal / sum noise over every cell (the pooled EVM's Es/N0)
};
CellTruth cellTruth(const Air& a, const Span& sp, const OfdmGeom& g) {
    CellTruth t;
    const auto s = cellPowers(a.clean, sp, g);
    const auto n = cellPowers(a.noise, sp, g);
    double ss = 0.0, nn = 0.0;
    for (size_t c = 0; c < s.size(); ++c) {
        t.carrier_db.push_back(db(s[c] / n[c]));
        ss += s[c];
        nn += n[c];
    }
    t.pooled_db = db(ss / nn);
    return t;
}

// The occupied cells' signal power per sample over the span's in-band (reference FIR) power, dB:
// what the meter's per-cell -> in-band conversion (x Nc*df/B) over-reads the in-band SNR by.
double cellsOverInBandDb(const Air& a, const Span& sp, const OfdmGeom& g) {
    const auto s = cellPowers(a.clean, sp, g);
    const size_t nsym = (sp.end - sp.begin) / g.sym;
    double sum = 0.0;
    for (double v : s) sum += v;
    const double n = static_cast<double>(g.cfg.fft_size);
    const double per_sample = 2.0 * sum / (n * n) / static_cast<double>(std::max<size_t>(1, nsym));
    return db(per_sample / bodiesMean(a.clean_sq, sp, g));
}

// The MI-effective SNR (true, dB) of per-carrier true SNRs at constellation `mod`.
double effectiveOfTruth(const std::vector<double>& carrier_db, Modulation mod) {
    double mi = 0.0;
    for (double s : carrier_db) mi += effective_snr::miPerBit(mod, s);
    mi /= static_cast<double>(carrier_db.size());
    return effective_snr::snrForMiDb(mod, mi);
}

int effIndex(Modulation mod) {
    for (size_t m = 0; m < effective_snr::kCount; ++m) {
        if (effective_snr::kModulations[m] == mod) return static_cast<int>(m);
    }
    return -1;
}

// The LTS meter's own per-cell -> in-band conversion: Nc * df / B (channel_equalizer_lts.cpp).
double meterCellToInBandDb(const OfdmGeom& g) {
    return db(static_cast<double>(g.cfg.num_carriers) * g.df / in_band::noiseBandwidthHz());
}

// ----------------------------------------------------------------------------------------------

struct Row {
    std::string family, estimate, frame;
    double noise_db = 0.0, truth_db = 0.0, published_db = 0.0;
    double model_sd_db = NAN;  // the reading's own modelled sampling error (ChannelSnr::sd_db)
};
std::vector<Row> rows;

void addRow(const std::string& family, const std::string& estimate, const std::string& frame,
            double noise_db, double truth_db, double published_db, const std::string& extra = "",
            double model_sd_db = NAN) {
    rows.push_back({family, estimate, frame, noise_db, truth_db, published_db, model_sd_db});
    std::printf("  %-20s %-14s %-5s noise %+6.1f  truth %+7.2f  published %+7.2f  err %+6.2f%s\n",
                family.c_str(), estimate.c_str(), frame.c_str(), noise_db, truth_db, published_db,
                published_db - truth_db, extra.c_str());
}

Bytes payloadBytes(size_t n, uint32_t seed) {
    Bytes b(n);
    uint32_t x = seed * 2654435761u + 12345u;
    for (auto& v : b) {
        x = x * 1664525u + 1013904223u;
        v = static_cast<uint8_t>(x >> 24);
    }
    return b;
}

struct Family {
    WaveformMode mode;
    Modulation mod;
    CodeRate rate;
    std::string name() const {
        return std::string(mode == WaveformMode::OFDM_NARROW ? "N " : "W ") + modulationToString(mod) +
               " " + codeRateToString(rate);
    }
};

struct OfdmPair {
    ModemEngine tx, rx;
    int cw = 0;
    explicit OfdmPair(const Family& f) {
        tx.setLogPrefix("TX");
        rx.setLogPrefix("RX");
        tx.setLocalCallsign(kLocal);
        rx.setLocalCallsign(kPeer);
        rx.setSynchronousMode(true);
        for (ModemEngine* e : {&tx, &rx}) {
            e->joinConnectedSession(f.mode, f.mod, f.rate);
            e->setCarrierLdpcInterleaver(true);
        }
        tx.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
        rx.setMcDpskSessionAddresses(v2::hashCallsign(kPeer), v2::hashCallsign(kLocal));
        cw = tx.getFixedFrameCodewords();
        rx.crossConnectedWaveform(f.mode, f.mod, f.rate, cw, 0, 0);
    }
    std::vector<Bytes> frames(uint32_t seed, const Family& f) const {
        const size_t cap = v2::getFixedFramePayloadCapacity(f.rate, cw);
        std::vector<Bytes> out;
        for (int i = 0; i < kMembers; ++i) {
            out.push_back(v2::makeFixedDataFrame(kLocal, kPeer, static_cast<uint16_t>(10 + i),
                                                 payloadBytes(cap, seed + static_cast<uint32_t>(i)),
                                                 f.rate, cw)
                              .serialize());
        }
        return out;
    }
};

// What the receiver published for one burst.
struct Heard {
    bool group = false;
    uint16_t frame_mask = 0;
    bool has_lts = false;
    float lts_db = NAN;
    std::vector<float> evm;
    std::vector<FrameCarrierReadings> carriers;
    std::vector<DecodeResult> observed;  // frames the decode observer saw (the descriptor, if any)
    std::vector<snr_scale::ChannelSnr> channel;  // the group's per-member channel SNRs (proven groups)
    bool group_proven = false;                   // a member's CRC or the descriptor proved the group
};
int g_unproven_groups = 0;  // groups whose channel SNRs the session would not consume

// The demodulator log since the last call: the meter's 1-LTS fallback and its noise source.
FILE* g_log = nullptr;
long g_log_pos = 0;
struct LogCounts {
    int lts_estimates = 0, fallback = 0, guard_source = 0;
};
LogCounts readLog() {
    LogCounts c;
    if (!g_log) return c;
    std::fflush(g_log);
    std::fseek(g_log, g_log_pos, SEEK_SET);
    char line[1024];
    while (std::fgets(line, sizeof(line), g_log)) {
        if (std::strstr(line, "LTS SNR estimate:")) {
            ++c.lts_estimates;
            if (std::strstr(line, "fallback, 1 training symbol")) ++c.fallback;
            if (std::strstr(line, "source=guard")) ++c.guard_source;
        }
    }
    g_log_pos = std::ftell(g_log);
    std::fseek(g_log, 0, SEEK_END);
    return c;
}

Heard receive(ModemEngine& rx, const std::vector<float>& heard) {
    Heard h;
    rx.setDecodeObserver([&](const DecodeResult& r) { h.observed.push_back(r); });
    rx.setBurstGroupCallback([&](uint16_t, const std::vector<Bytes>&, bool, float, uint16_t mask,
                                 uint8_t, bool geometry_proven) {
        if (h.group) return;  // the first group is this burst's
        h.group = true;
        h.frame_mask = mask;
        h.has_lts = rx.hasLastOFDMBroadbandSNR();
        h.lts_db = rx.getLastOFDMBroadbandSNR();
        h.evm = rx.getLastGroupEvmSnrFrames();
        h.carriers = rx.getLastGroupFrameCarriers();
        // The channel SNRs the session consumes: a CRC-proven group's only (modem_protocol_binding,
        // BUG-GROUP-CHANNEL-SNR-UNPROVEN); an unproven group's are counted, not judged.
        h.group_proven = mask != 0 || geometry_proven;
        if (h.group_proven) {
            h.channel = rx.getLastGroupChannelSnrFrames();
        } else {
            ++g_unproven_groups;
        }
    });
    constexpr size_t kChunk = 960;
    for (size_t i = 0; i < heard.size(); i += kChunk) {
        rx.feedAudio(heard.data() + i, std::min(kChunk, heard.size() - i));
        rx.processRxBuffer();
    }
    rx.setDecodeObserver(nullptr);
    rx.setBurstGroupCallback(nullptr);
    return h;
}

// One frame's EVM (pooled) and carriers against the truths of its data span.
// The system's own floor per family: the EVM SNR (true scale) of a noise-free burst - the TX clip's
// distortion plus whatever the receiver adds. The decoder sees noise plus that floor (SNDR).
constexpr float kFloorNoiseDb = -200.0f;
std::map<std::string, std::vector<double>> g_floor;
std::map<std::string, double> g_pad_floor;  // the zero pad cells' own floor, predicted
std::map<std::string, std::vector<double>> g_lts_pair_sdr;  // the TX LTS pairs' SDR, noise-free
double floorDb(const std::string& fam) {
    const auto it = g_floor.find(fam);
    if (it == g_floor.end() || it->second.empty()) return NAN;
    double inv = 0.0;
    for (double v : it->second) inv += std::pow(10.0, -v / 10.0);
    return -10.0 * std::log10(inv / static_cast<double>(it->second.size()));
}

void scoreEvm(const std::string& fam, const std::string& which, double noise_db, const Air& a,
              const Span& data, const OfdmGeom& g, Modulation mod, float evm,
              const FrameCarrierReadings* carriers) {
    const CellTruth t = cellTruth(a, data, g);
    char extra[160];
    if (noise_db <= kFloorNoiseDb + 1.0) {
        // The floor burst: no truth to score against, only the floor to record.
        if (!std::isfinite(evm)) {
            std::printf("    %s floor %s: no EVM reading\n", fam.c_str(), which.c_str());
            return;
        }
        const double mapped = effective_snr::trueSnrAtReadingDb(mod, evm);
        if (which != "desc") g_floor[fam].push_back(mapped);
        std::printf("  %-20s floor %-5s EVM reading %+.2f -> true %+.2f dB (pooled noise-free)\n", fam.c_str(),
                    which.c_str(), evm, mapped);
        if (std::getenv("TRUTH_FLOOR_DIAG") && carriers && carriers->measured() &&
            carriers->carriers.size() == g.freqs.size()) {
            std::printf("    per-carrier (Hz:reading):");
            for (size_t c = 0; c < g.freqs.size(); ++c) {
                std::printf(" %.0f:%.1f%s", g.freqs[c], carriers->carriers[c].reading_db,
                            carriers->carriers[c].weight > 0.0 ? "" : "(w0)");
            }
            std::printf("\n");
        }
        return;
    }
    if (std::isfinite(evm)) {
        const double mapped = effective_snr::trueSnrAtReadingDb(mod, evm);
        std::snprintf(extra, sizeof(extra), "  (raw reading %+.2f, in-band via Nc*df/B %+.2f vs data in-band truth %+.2f)",
                      evm, mapped + meterCellToInBandDb(g), a.trueSnrDb(data));
        addRow(fam, "E8 evm(true)", which, noise_db, t.pooled_db, mapped, extra);
        const double fl = which == "desc" ? NAN : floorDb(fam);
        if (std::isfinite(fl)) {
            // Against SNDR: the channel noise plus the system's measured floor.
            const double sndr = -10.0 * std::log10(std::pow(10.0, -t.pooled_db / 10.0) + std::pow(10.0, -fl / 10.0));
            addRow(fam, "E8 vs SNDR", which, noise_db, sndr, mapped);
        }
    }
    if (carriers && carriers->measured()) {
        if (carriers->carriers.size() != g.bins.size()) {
            std::printf("    %s %s: %zu carrier readings for %zu occupied carriers - not mapped\n",
                        fam.c_str(), which.c_str(), carriers->carriers.size(), g.bins.size());
            return;
        }
        const Modulation fm = carriers->frame_mod;
        double e = 0.0, e2 = 0.0;
        int n = 0;
        double worst = 0.0;
        size_t worst_c = 0;
        for (size_t c = 0; c < g.bins.size(); ++c) {
            const auto& r = carriers->carriers[c];
            if (!(r.weight > 0.0)) continue;
            const double err = effective_snr::trueSnrAtReadingDb(fm, r.reading_db) - t.carrier_db[c];
            e += err;
            e2 += err * err;
            ++n;
            if (std::fabs(err) > std::fabs(worst)) {
                worst = err;
                worst_c = c;
            }
        }
        if (n > 0) {
            const double mean = e / n;
            const double sd = std::sqrt(std::max(0.0, e2 / n - mean * mean));
            std::snprintf(extra, sizeof(extra), "  (%d carriers, sd %.2f, worst %+.2f at %.0f Hz)", n, sd,
                          worst, g.freqs[worst_c]);
            // Per-carrier: published = truth + mean error, so the row's err is the mean error.
            const double tmean = [&] {
                double s = 0.0;
                for (double v : t.carrier_db) s += v;
                return s / static_cast<double>(t.carrier_db.size());
            }();
            addRow(fam, "E9 carrier", which, noise_db, tmean, tmean + mean, extra);
        }
        const int k = effIndex(fm);
        const auto eff = effective_snr::effectiveSnrsDb(fm, carriers->carriers);
        if (k >= 0 && std::isfinite(eff[static_cast<size_t>(k)])) {
            // I_m saturates (QPSK ~15 dB, 64QAM ~32): within 1 dB of it the inversion is clamped by
            // design (effective_snr.hpp), so such rows are printed, not judged.
            const double sat = effective_snr::snrForMiDb(fm, effective_snr::miPerBit(fm, 80.0));
            const double te = effectiveOfTruth(t.carrier_db, fm);
            addRow(fam, te < sat - 1.0 ? "E9 effective" : "E9 eff(sat)", which, noise_db, te,
                   eff[static_cast<size_t>(k)]);
        }
    }
}

// A burst's frames on the clean signal: each frame's LTS and data spans (the data from the LTS's
// end, as long as the frame's codewords make it), the descriptor first when there is one.
struct BurstSpans {
    bool ok = false, has_desc = false;
    std::vector<Span> lts, data;
};
BurstSpans burstSpans(const Air& a, const OfdmGeom& g, const std::string& fam, float noise_db) {
    BurstSpans b;
    const Span act = activeSpan(a.clean);
    const auto hits = locateLtsAll(a, g, act);
    // The members are the last kMembers frames; one frame ahead of them is the descriptor. (Where
    // the rung's pilot grid is the control profile's, e.g. 64QAM R3/4 at sp5, the descriptor's LTS
    // is a data frame's, so its kind cannot tell them apart.)
    size_t descs = 0;
    for (const auto& h : hits) descs += h.kind == LtsKind::Descriptor ? 1 : 0;
    const int n = static_cast<int>(hits.size());
    const bool shape = (n == kMembers && descs == 0) ||
                       (n == kMembers + 1 && (descs == 0 || (descs == 1 && hits.front().kind == LtsKind::Descriptor)));
    if (!shape) {
        std::printf("    %s noise %+.0f: %d LTSs (%zu descriptor-like) located for %d members - skipped\n",
                    fam.c_str(), noise_db, n, descs, kMembers);
        return b;
    }
    b.has_desc = n == kMembers + 1;
    for (size_t j = 0; j < hits.size(); ++j) {
        const size_t lts_end = hits[j].pos + g.L;
        const size_t nsym = (b.has_desc && j == 0) ? g.desc_symbols : g.data_symbols;
        size_t data_end = lts_end + nsym * g.sym;
        const size_t limit = j + 1 < hits.size() ? hits[j + 1].pos : act.end;
        if (data_end > limit) {
            std::printf("    %s noise %+.0f: frame %zu's %zu data symbols overrun the next LTS by %zu samples\n",
                        fam.c_str(), noise_db, j, nsym, data_end - limit);
            data_end = limit;
        }
        b.lts.push_back({hits[j].pos, lts_end});
        b.data.push_back({lts_end, data_end});
    }
    b.ok = true;
    return b;
}

// The channel SNR's truth over a span: the dial (INV-SNR-SCALE-001) - the transmitter's peak power
// A^2/2 over the noise's own in-band power there, less snr_scale::kPepOverChannelDb - plus, on a
// fading channel, the fade the span saw (the channel SNR is what the span received).
double dialTruthDb(const Air& a, const Span& sp, const OfdmGeom& g) {
    return db(0.5 * static_cast<double>(kRadioPeak) * kRadioPeak / ltsN(a, sp, g)) - snr_scale::kPepOverChannelDb +
           ltsFadeDb(a, sp, g);
}

// One LTS meter reading's standard deviation: its noise power from K complex carrier differences
// (2K real degrees of freedom: var ln = 1 / K), 10 log10(e) / sqrt(K) - 0.61 dB wideband (K = 51),
// 0.95 dB at 500 Hz (K = 21), the measured per-frame sd.
double meterSigmaDb(bool narrow) { return 10.0 * std::log10(std::exp(1.0)) / std::sqrt(narrow ? 21.0 : 51.0); }

// A frame's channel SNR against the dial. Every frame's estimate is scored, whatever its status: a
// frame whose TRUE level lies inside its estimator's certified range is a "channel" row (judged), one
// outside it a "channel(out)" row (printed). Classifying by the reading instead would keep, near an
// edge, only the frames that read inside the range - a biased sample (snr_scale.hpp, ChannelSnr). A
// bound (the reading outside the range) must hold within `bound_tol` (1 dB) of its value, boundDb(): the
// range's edge widened to the reading's own two-sigma limit (a frame just inside the range reads outside
// it that often, and a power ratio near its floor errs far lower in dB than higher).
int g_bounds = 0, g_bound_violations = 0;
void scoreChannel(const std::string& fam, const std::string& which, double noise_db, const Air& a,
                  const Span& sp, const OfdmGeom& g, const snr_scale::ChannelSnr& c, double bound_tol = 1.0) {
    const double truth = dialTruthDb(a, sp, g);
    if (!c.estimated()) return;
    const bool inside = truth >= c.lo_db && truth <= c.hi_db;
    char sd[32] = "";
    if (std::isfinite(c.sd_db)) std::snprintf(sd, sizeof(sd), "  sd %.2f", c.sd_db);
    addRow(fam, inside ? "channel" : "channel(out)", which, noise_db, truth, c.db, sd, c.sd_db);
    if (c.status == snr_scale::ChannelStatus::AtMost || c.status == snr_scale::ChannelStatus::AtLeast) {
        ++g_bounds;
        const double edge = c.boundDb();
        const bool ok = c.status == snr_scale::ChannelStatus::AtMost ? truth <= edge + bound_tol
                                                                     : truth >= edge - bound_tol;
        if (!ok) {
            ++g_bound_violations;
            std::printf("    %s %s noise %+.0f: channel %s %.2f (read %.2f) but the dial is %.2f\n", fam.c_str(),
                        which.c_str(), noise_db, snr_scale::channelStatusToString(c.status), edge, c.db, truth);
        }
    }
}

// Per noise level, each family's mean channel-SNR error (published - dial) and the spread across
// families: what a rung or bandwidth switch moves the channel SNR by on a static channel.
void channelSpread() {
    std::map<double, std::map<std::string, std::pair<double, int>>> by;
    for (const Row& r : rows) {
        if (r.estimate != "channel") continue;
        auto& e = by[r.noise_db][r.family];
        e.first += r.published_db - r.truth_db;
        ++e.second;
    }
    std::printf("== channel SNR, mean error (published - dial) per family; spread across families ==\n");
    for (const auto& [noise, fams] : by) {
        double lo = 1e9, hi = -1e9;
        std::printf("  noise %+5.0f:", noise);
        for (const auto& [fam, e] : fams) {
            const double m = e.first / e.second;
            lo = std::min(lo, m);
            hi = std::max(hi, m);
            std::printf("  %s %+.2f (%d)", fam.c_str(), m, e.second);
        }
        std::printf("  | spread %.2f dB\n", fams.size() > 1 ? hi - lo : 0.0);
    }
}

void runBurst(const Family& f, float noise_db, uint32_t seed, std::mt19937& rng) {
    OfdmPair p(f);
    const std::string fam = f.name();
    const OfdmGeom g = ofdmGeometry(p.tx.getConfig(), f.mod, f.rate, p.cw);
    const auto sent = p.frames(seed, f);
    const Air a = onAir(p.tx.transmitBurst(sent, static_cast<uint16_t>(1 + seed % 7)), noise_db, rng);
    const BurstSpans bs = burstSpans(a, g, fam, noise_db);
    if (!bs.ok) {
        ++failures;
        return;
    }
    const bool has_desc = bs.has_desc;
    const std::vector<Span>& lts_sp = bs.lts;
    const std::vector<Span>& data_sp = bs.data;
    const size_t m0 = has_desc ? 1 : 0;  // the first member's frame index
    // TRUTH_FOCUS="<family>|<noise dB>" (with TRUTH_VERBOSE=1 for the decoder's log): only that
    // family's bursts at that level are received. Every other burst still goes on the air, so the
    // noise and the fade of the focused ones are the full run's. Prints the transmitter's true spans
    // (samples into the received audio, the decoder's absolute positions).
    if (const char* e = std::getenv("TRUTH_FOCUS")) {
        const std::string want(e);
        const size_t bar = want.find('|');
        const bool focused = bar != std::string::npos && want.substr(0, bar) == fam &&
                             std::fabs(std::atof(want.c_str() + bar + 1) - noise_db) < 0.01;
        if (!focused) return;
        std::printf("  focus %s noise %+.0f seed %u: frames", fam.c_str(), noise_db, seed);
        for (size_t j = 0; j < lts_sp.size(); ++j) {
            std::printf(" %s LTS %zu (channel %+.2f dB) data [%zu,%zu)",
                        j < m0 ? "desc" : ("m" + std::to_string(j - m0)).c_str(), lts_sp[j].begin,
                        dialTruthDb(a, lts_sp[j], g), data_sp[j].begin, data_sp[j].end);
        }
        std::printf("\n");
        std::fflush(stdout);
    }
    if (noise_db <= kFloorNoiseDb + 1.0) {
        // The transmitter's LTS pairs (INV-TX-LTS-UNCLIPPED-001): each frame's two training symbols
        // leave the TX as the modulator's repeated waveform (a group-start marker's negated), so the LTS meter's
        // difference holds the channel's noise alone. Pair SDR = symbol power over the power of the
        // symbols' difference, over each symbol's FFT window on the clean render - placed kEarly
        // samples into the CP, as a receiver places it: the locator's correlation peak on a clipped
        // LTS jitters by a sample, and a window late by d reads d samples of the next symbol, which
        // no repeat can match (the receiver's own ISI guard).
        constexpr size_t kEarly = 8;
        const size_t n = g.cfg.fft_size;
        const size_t cp = g.sym - n;
        for (size_t j = 0; j < lts_sp.size(); ++j) {
            const size_t b1 = lts_sp[j].begin + cp - kEarly, b2 = lts_sp[j].begin + g.sym + cp - kEarly;
            double e = 0.0, d_same = 0.0, d_neg = 0.0;
            for (size_t k = 0; k < n; ++k) {
                const double x1 = a.clean[b1 + k], x2 = a.clean[b2 + k];
                e += x1 * x1;
                d_same += (x1 - x2) * (x1 - x2);
                d_neg += (x1 + x2) * (x1 + x2);
            }
            const double sdr = db(e / std::max(1e-30, std::min(d_same, d_neg)));
            g_lts_pair_sdr[fam].push_back(sdr);
            std::printf("  %-20s lts pair %-5s SDR %+.1f dB (%s)\n", fam.c_str(),
                        j < m0 ? "desc" : ("m" + std::to_string(j - m0)).c_str(), sdr,
                        d_neg < d_same ? "negated" : "repeated");
        }
    }
    const Heard h = receive(p.rx, a.heard);
    const LogCounts lc = readLog();
    if (lc.fallback > 0) {
        std::printf("    %s noise %+.0f: the LTS meter took its 1-symbol fallback %d time(s) of %d\n",
                    fam.c_str(), noise_db, lc.fallback, lc.lts_estimates);
    }
    if (std::getenv("TRUTH_FOCUS")) {
        std::printf("  focus group: %s mask 0x%x proven %d, %zu frames observed\n", h.group ? "delivered" : "none",
                    h.frame_mask, h.group_proven ? 1 : 0, h.observed.size());
        std::fflush(stdout);
    }
    if (!h.group) {
        std::printf("    %s noise %+.0f: no group delivered\n", fam.c_str(), noise_db);
        return;
    }
    // E7: the meter at the group's delivery, against the last member's LTS.
    const size_t last = lts_sp.size() - 1;
    if (h.has_lts && std::isfinite(h.lts_db)) {
        const CellTruth lt = cellTruth(a, lts_sp[last], g);
        char extra[200];
        // The meter estimates the LTS cells' SNR and converts it with x Nc*df/B: "per-cell x Nc*df/B"
        // is what a perfect per-cell estimator would publish, so published minus it is the
        // estimator's own error and it minus the in-band truth the conversion's.
        std::snprintf(extra, sizeof(extra),
                      "  (data in-band truth %+.2f; LTS per-cell %+.2f x Nc*df/B = %+.2f; guard-sourced %d/%d)",
                      a.trueSnrDb(data_sp[last]), lt.pooled_db, lt.pooled_db + meterCellToInBandDb(g),
                      lc.guard_source, lc.lts_estimates);
        addRow(fam, "E7 lts", "last", noise_db, ltsTrueSnrDb(a, lts_sp[last], g), h.lts_db, extra);
        addRow(fam, "E7 vs data", "last", noise_db, a.trueSnrDb(data_sp[last]), h.lts_db);
    }
    // E8 / E9 per member.
    for (int i = 0; i < kMembers; ++i) {
        const size_t j = m0 + static_cast<size_t>(i);
        if (!(h.frame_mask & (1u << i))) {
            std::printf("    %s noise %+.0f: member %d failed\n", fam.c_str(), noise_db, i);
        }
        const float evm = i < static_cast<int>(h.evm.size()) ? h.evm[static_cast<size_t>(i)] : NAN;
        const FrameCarrierReadings* cr =
            i < static_cast<int>(h.carriers.size()) ? &h.carriers[static_cast<size_t>(i)] : nullptr;
        scoreEvm(fam, "m" + std::to_string(i), noise_db, a, data_sp[j], g, f.mod, evm, cr);
        if (noise_db > kFloorNoiseDb + 1.0 && i < static_cast<int>(h.channel.size())) {
            scoreChannel(fam, "m" + std::to_string(i), noise_db, a, lts_sp[j], g, h.channel[static_cast<size_t>(i)]);
        }
    }
    // The descriptor, if the decode observer saw it with readings.
    for (const DecodeResult& r : h.observed) {
        if (!has_desc || !r.success) continue;
        if (r.has_ofdm_broadband_snr_db) {
            addRow(fam, "E7 lts", "desc", noise_db, ltsTrueSnrDb(a, lts_sp[0], g), r.ofdm_broadband_snr_db);
        }
        if (r.has_evm_snr_db) {
            const Modulation dm = r.snr_mod != Modulation::AUTO ? r.snr_mod : f.mod;
            scoreEvm(fam, "desc", noise_db, a, data_sp[0], g, dm, r.evm_snr_db, &r.frame_carriers);
        }
    }
}

// ----------------------------------------------------------------------------------------------

// `sigma_floor`: the reading's known per-sample standard deviation, used when the sample's own is
// smaller (one or two readings say nothing about their scatter).
void judge(const std::string& family, const std::string& estimate, double lo, double hi, double tol,
           double sigma_floor = 0.0) {
    std::map<double, std::vector<const Row*>> by_level;
    for (const Row& r : rows) {
        if (r.family == family && r.estimate == estimate) by_level[r.noise_db].push_back(&r);
    }
    if (by_level.empty()) {
        std::printf("[----] %s %s: no readings\n", family.c_str(), estimate.c_str());
        return;
    }
    for (const auto& [noise, rs] : by_level) {
        double t = 0.0, e = 0.0, e2 = 0.0, m2 = 0.0;
        int nm = 0;
        for (const Row* r : rs) {
            t += r->truth_db;
            e += r->published_db - r->truth_db;
            e2 += (r->published_db - r->truth_db) * (r->published_db - r->truth_db);
            if (std::isfinite(r->model_sd_db)) {
                m2 += r->model_sd_db * r->model_sd_db;
                ++nm;
            }
        }
        // A row that models its own scatter (the channel SNR's chosen reading) raises the floor.
        const double floor_here = nm > 0 ? std::max(sigma_floor, std::sqrt(m2 / nm)) : sigma_floor;
        const double n = static_cast<double>(rs.size());
        t /= n;
        e /= n;
        const double sd = std::sqrt(std::max(0.0, e2 / n - e * e));
        char buf[220];
        std::snprintf(buf, sizeof(buf), "%s %s at truth %+.1f dB: mean error %+.2f dB (sd %.2f, %zu)",
                      family.c_str(), estimate.c_str(), t, e, sd, rs.size());
        if (t < lo || t > hi) {
            std::printf("[----] %s - outside [%+.0f, %+.0f], not judged\n", buf, lo, hi);
            continue;
        }
        // The bias bound plus the readings' own sampling error (z standard errors, z family-wise over
        // the run's cells, truth_judge.hpp): one LTS reading per burst from 51 (wideband) or 21
        // (500 Hz) carrier differences scatters 0.6-0.9 dB.
        truth_judge::add(buf, std::fabs(e), tol, std::max(sd, floor_here) / std::sqrt(n));
    }
}

// The warm burst's levels, noise-free.
float typicalDb(std::vector<float> x) {
    radio::normalizeTxBurstForHardware(x, kRadioPeak);
    return 20.0f * std::log10(radio::measureTxBurstInBandRms(x).in_band_typical_rms);
}

// Every rung of the catalog on both geometries: the span-level table covers what a session can send.
std::vector<Family> levelFamilies() {
    std::vector<Family> out;
    for (WaveformMode mode : {WaveformMode::OFDM_CHIRP, WaveformMode::OFDM_NARROW}) {
        for (const auto& r : protocol::rung::kOfdm) out.push_back({mode, r.mod, r.rate});
    }
    return out;
}

void txLevels(const std::vector<Family>& fams) {
    std::mt19937 rng(3);
    float handshake_db = 0.0f;
    {
        ModemEngine m;
        m.setLogPrefix("TXLEVEL");
        m.setLocalCallsign(kLocal);
        handshake_db = typicalDb(m.transmit(v2::ConnectFrame::makeConnect(kLocal, kPeer, 0xFF, 0x00).serialize()));
    }
    // A constant envelope at the radio's peak: a mid-band tone of amplitude 0.8 (|H| ~ 1 there).
    const double ce_db = db(static_cast<double>(kRadioPeak) * kRadioPeak / 2.0);
    std::printf("== TX levels (peak control %s), warm burst, noise-free, peak %.2f ==\n",
                peak_control::enabled() ? "on" : "off", kRadioPeak);
    std::printf("  CONNECT typical in-band %+.2f dB re 1; a constant envelope at the peak %+.2f dB\n",
                handshake_db * 1.0, ce_db);
    std::printf("  %-18s %9s %9s %9s %11s %11s %9s %9s %9s %9s\n", "rung", "LTS-data", "data-CE", "LTS-CE",
                "below CONN", "catalog", "conv LTS", "conv data", "LTS sd", "snr_scale");
    const int kBursts = std::getenv("TRUTH_LEVEL_BURSTS") ? std::atoi(std::getenv("TRUTH_LEVEL_BURSTS")) : 4;
    const bool same_payload = std::getenv("TRUTH_SAME_PAYLOAD") != nullptr;
    const char* only = std::getenv("TRUTH_FAMILY");
    for (const Family& f : fams) {
        if (only && f.name().find(only) == std::string::npos) continue;
        OfdmPair p(f);
        const OfdmGeom g = ofdmGeometry(p.tx.getConfig(), f.mod, f.rate, p.cw);
        p.tx.transmitBurst(p.frames(77, f), 4);  // the warm burst is what most of a session sends
        double lts_data = 0.0, data_ce = 0.0, below_conn = 0.0, lts_conv = 0.0, data_conv = 0.0;
        std::vector<double> lts_ce, data_ce_bursts;
        for (int b = 0; b < kBursts; ++b) {
            const std::vector<float> burst =
                p.tx.transmitBurst(p.frames(same_payload ? 77u : 77u + 101u * static_cast<uint32_t>(b), f), 4);
            const Air a = onAir(burst, -200.0f, rng);
            const BurstSpans bs = burstSpans(a, g, f.name() + " (TX level)", -200.0f);
            if (!bs.ok) continue;
            double lp = 0.0, dp = 0.0, lc = 0.0, dc = 0.0;
            int n = 0;
            for (size_t j = bs.has_desc ? 1 : 0; j < bs.lts.size(); ++j, ++n) {
                lp += ltsS(a, bs.lts[j], g);
                dp += a.s(bs.data[j]);
                lc += cellsOverInBandDb(a, bs.lts[j], g);
                dc += cellsOverInBandDb(a, bs.data[j], g);
            }
            if (n == 0) continue;
            lts_ce.push_back(db(lp / n) - ce_db);
            data_ce_bursts.push_back(db(dp / n) - ce_db);
            if (std::getenv("TRUTH_LEVELS_ONLY")) {
                // Where the burst's peak sample sits, and each member's LTS level.
                size_t at = 0;
                float pk = 0.0f;
                for (size_t i = 0; i < a.clean.size(); ++i) {
                    if (std::fabs(a.clean[i]) > pk) { pk = std::fabs(a.clean[i]); at = i; }
                }
                std::string where = "outside";
                for (size_t j = 0; j < bs.lts.size(); ++j) {
                    if (at >= bs.lts[j].begin && at < bs.lts[j].end) where = "LTS " + std::to_string(j);
                    if (at >= bs.data[j].begin && at < bs.data[j].end) {
                        where = "data " + std::to_string(j) + " (+" + std::to_string(at - bs.data[j].begin) + " / -" +
                                std::to_string(bs.data[j].end - at) + ")";
                    }
                }
                if (at < bs.lts.front().begin) where = "before frame 0";
                std::printf("    burst %d: desc %d, %zu frames, peak %.3f at %s; LTS levels", b, bs.has_desc ? 1 : 0,
                            bs.lts.size(), pk, where.c_str());
                for (size_t j = 0; j < bs.lts.size(); ++j) std::printf(" %+.2f", db(ltsS(a, bs.lts[j], g)) - ce_db);
                std::printf("\n");
            }
            lts_data += db(lp / dp);
            data_ce += db(dp / n) - ce_db;
            below_conn += handshake_db - typicalDb(burst);
            lts_conv += lc / n;
            data_conv += dc / n;
        }
        const double nb = static_cast<double>(lts_ce.size());
        if (nb == 0) {
            std::printf("  %-18s no burst located\n", f.name().c_str());
            ++failures;
            continue;
        }
        double m = 0.0, m2 = 0.0;
        for (double x : lts_ce) { m += x; m2 += x * x; }
        m /= nb;
        const double sd = std::sqrt(std::max(0.0, m2 / nb - m * m));
        const float catalog = f.mode == WaveformMode::OFDM_CHIRP ? tx_level::ofdmBelowHandshakeDb(f.mod, f.rate)
                                                                 : NAN;
        snr_scale::SpanId id{snr_scale::Span::OfdmLts, f.mod, f.rate};
        id.narrow = f.mode == WaveformMode::OFDM_NARROW;
        const double table = snr_scale::levelDb(id);
        // The table holds the LTS span's level: on the production TX within 0.15 dB of every burst's
        // mean here (or 3 burst sd); a linear TX's level is its burst's random crest (one burst
        // scatters ~0.5 dB), judged within 1.5 dB.
        const double allow = peak_control::enabled() ? std::max(0.15, 3.0 * sd) : 1.5;
        // The data span's level the same way (the anchors' scale: the pick on the channel SNR judges
        // each rung at what its data sees, snr_scale::spanSnrDb).
        double dm = 0.0, dm2 = 0.0;
        for (double x : data_ce_bursts) { dm += x; dm2 += x * x; }
        dm /= nb;
        const double dsd = std::sqrt(std::max(0.0, dm2 / nb - dm * dm));
        snr_scale::SpanId did = id;
        did.span = snr_scale::Span::OfdmData;
        const double data_table = snr_scale::levelDb(did);
        const double data_allow = peak_control::enabled() ? std::max(0.15, 3.0 * dsd) : 1.5;
        const bool data_ok = std::isfinite(data_table) && std::fabs(dm - data_table) <= data_allow;
        const bool ok = std::isfinite(table) && std::fabs(m - table) <= allow && data_ok;
        if (!ok) ++failures;
        if (!data_ok) {
            std::printf("  %-18s data level %+.2f dB (sd %.2f) against snr_scale's %+.2f: FAIL\n",
                        f.name().c_str(), dm, dsd, data_table);
        }
        std::printf("  %-18s %+9.2f %+9.2f %+9.2f %+11.2f %+11.2f %+9.2f %+9.2f %9.2f %+6.2f %s\n",
                    f.name().c_str(), lts_data / nb, data_ce / nb, m, below_conn / nb, catalog, lts_conv / nb,
                    data_conv / nb, sd, table, ok ? "ok" : "FAIL");
    }
    std::printf("  (LTS-data: LTS span over data span in-band power; data-CE / LTS-CE: in-band power under a\n"
                "   constant envelope at the peak; below CONN: CONNECT typical minus this burst's typical\n"
                "   in-band level, the catalog's tx_crest_below_handshake_db definition; conv: the occupied\n"
                "   cells' power over the reference-FIR in-band power of the LTS / data span - how far the\n"
                "   meter's per-cell x Nc*df/B conversion over-reads the in-band SNR; LTS sd: over the bursts;\n"
                "   snr_scale: phy/core/snr_scale.hpp's LTS level, judged within max(0.15, 3 sd); its data\n"
                "   level is judged against data-CE the same way)\n");
}

}  // namespace

int main() {
    const bool verbose = std::getenv("TRUTH_VERBOSE") != nullptr;
    // The demodulator's INFO lines go to a scratch file read back per burst (the LTS meter's fallback
    // and noise source); everything else at WARN unless TRUTH_VERBOSE.
    g_log = std::tmpfile();
    if (g_log && !verbose) {
        setLogFile(g_log);
        clearLogCategories();
        setLogCategory("demod", true);
        setLogLevel(LogLevel::INFO);
    } else {
        setLogLevel(verbose ? LogLevel::INFO : LogLevel::WARN);
    }
    std::printf("peak control %s\n", peak_control::enabled() ? "ON (production)" : "OFF (ULTRA_PEAK_CONTROL=0)");
    std::mt19937 rng(20261211);
    const std::vector<Family> fams = {
        {WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2},
        {WaveformMode::OFDM_CHIRP, Modulation::QAM8, CodeRate::R2_3},
        {WaveformMode::OFDM_CHIRP, Modulation::QAM16, CodeRate::R2_3},
        {WaveformMode::OFDM_CHIRP, Modulation::QAM32, CodeRate::R2_3},
        {WaveformMode::OFDM_CHIRP, Modulation::QAM64, CodeRate::R3_4},
        {WaveformMode::OFDM_NARROW, Modulation::QPSK, CodeRate::R1_2},
        {WaveformMode::OFDM_NARROW, Modulation::QAM16, CodeRate::R2_3},
    };
    if (std::getenv("TRUTH_LEVELS_ONLY")) {  // the noise-free span levels alone
        txLevels(levelFamilies());
        return failures ? 1 : 0;
    }
    // Noise re the modem reference: true in-band SNR about +35 .. -5 dB on a wideband burst.
    const float levels[] = {-36.0f, -28.0f, -20.0f, -12.0f, -6.0f, 0.0f, 4.0f};
    const char* only = std::getenv("TRUTH_FAMILY");  // a substring of the family name (smoke runs)
    for (const Family& f : fams) {
        if (only && f.name().find(only) == std::string::npos) continue;
        const OfdmPair probe(f);
        const OfdmGeom g = ofdmGeometry(probe.tx.getConfig(), f.mod, f.rate, probe.cw);
        std::printf("== %s: FFT %u, %u carriers, df %.3f Hz, cw %d (%zu symbols), LTS %zu samples, "
                    "meter Nc*df/B %+.2f dB ==\n",
                    f.name().c_str(), g.cfg.fft_size, g.cfg.num_carriers, g.df, probe.cw, g.data_symbols,
                    g.L, meterCellToInBandDb(g));
        {
            // The last symbol's unused data cells: the modulator sends them as 0+0j (modulator.cpp, "Pad
            // if needed"); a decision-directed EVM that counts them decides each onto the constellation's
            // innermost point. Expected pooled floor = sum |d|^2 / (pad x E_min).
            const int sp = ofdm_link_adaptation::recommendedPilotSpacing(f.mod, f.rate);
            const int nd = ofdm_link_adaptation::dataCarrierCount(static_cast<int>(g.cfg.num_carriers), true, sp);
            const int bpc = static_cast<int>(getBitsPerSymbol(f.mod));
            const int bits = probe.cw * 648;
            const int last_bits = bits - static_cast<int>(g.data_symbols - 1) * nd * bpc;
            const int used = (last_bits + bpc - 1) / bpc;
            const int pad = nd - used;
            // The innermost point's energy on the unit-average constellation (constellation_map.hpp:
            // 16QAM 2/10, 32QAM 8x4 rectangular 2/26, 64QAM 2/42; PSK 1).
            const double e_min = f.mod == Modulation::QAM16 ? 0.2 : f.mod == Modulation::QAM32 ? 2.0 / 26.0
                               : f.mod == Modulation::QAM64 ? 2.0 / 42.0 : 1.0;
            const double cells = static_cast<double>(g.data_symbols) * nd;
            g_pad_floor[f.name()] = pad > 0 ? 10.0 * std::log10(cells / (pad * e_min)) : NAN;
            std::printf("   pilot spacing %d, %d data carriers, last symbol %d of %d cells used: %d zero pad cells "
                        "(expected pooled EVM floor %s)\n",
                        sp, nd, used, nd, pad,
                        pad > 0 ? (std::to_string(10.0 * std::log10(cells / (pad * e_min))).substr(0, 5) + " dB").c_str()
                                : "none");
        }
        uint32_t seed = 1;
        for (int b = 0; b < 2; ++b) runBurst(f, kFloorNoiseDb, 1000 + seed++, rng);
        // TRUTH_BURSTS: bursts per level (statistical certification runs; 2 in CTest).
        const int bursts = std::getenv("TRUTH_BURSTS") ? std::max(1, std::atoi(std::getenv("TRUTH_BURSTS"))) : 2;
        for (float noise : levels) {
            for (int b = 0; b < bursts; ++b) runBurst(f, noise, seed++, rng);
        }
    }
    // The floors: the measured noise-free EVM, the pad cells' predicted share, and what remains (the
    // TX clip's data-cell SDR as the receiver sees it) beside the code's own model of it, D(h) at the
    // rung's chosen headroom (peak_control::chooseHeadroom, the curve tools/peak_control_measure took).
    // On a fading channel (TRUTH_CHANNEL) only the channel SNR is judged (the floors and the span
    // levels are the transmitter's, which the static run measures).
    const bool fading = truthChannel() != nullptr;
    if (!fading) {
    std::printf("== floors (noise-free EVM, true scale) ==\n");
    std::printf("  %-14s %9s %9s %11s %9s %7s\n", "family", "measured", "pad", "rest (SDR)", "model D", "h");
    for (const Family& f : fams) {
        if (only && f.name().find(only) == std::string::npos) continue;
        const double fl = floorDb(f.name());
        const auto pit = g_pad_floor.find(f.name());
        const double pad = pit != g_pad_floor.end() ? pit->second : NAN;
        double rest = fl;
        if (std::isfinite(pad)) {
            const double inv = std::pow(10.0, -fl / 10.0) - std::pow(10.0, -pad / 10.0);
            rest = inv > 0.0 ? -10.0 * std::log10(inv) : INFINITY;
        }
        const uint8_t rung = protocol::coherentRungIndexFor(f.mod, f.rate);
        const auto choice = peak_control::enabled() && rung != protocol::kRungIdxNone
            ? peak_control::chooseHeadroom(protocol::evmDecodeThresholdDb(rung))
            : peak_control::Choice{};
        std::printf("  %-14s %+9.2f %+9.2f %+11.2f %+9.2f %7.1f\n", f.name().c_str(), fl, pad, rest,
                    choice.sdr_db, choice.h_db);
    }
    if (!std::getenv("TRUTH_NO_TX_LEVELS")) txLevels(levelFamilies());
    }

    // Each estimate against its own definition (an empty range prints the rows, judges none):
    //   E7  the LTS span's CHANNEL SNR (a power ratio) from +2 dB (BUG-OFDM-LTS-METER-LOW-CENSOR
    //       below). On a linear TX to +40 dB. On the production TX the two LTS symbols leave the clip
    //       with different distortion, which the meter counts as noise: it floors at 34-47 dB wideband
    //       and 21-30 dB at 500 Hz (BUG-OFDM-LTS-METER-CLIP-FLOOR), so to +28 / +20 dB there.
    //       Its data span differs by the rung's LTS-over-data level: printed.
    //   E8  the frame's DECODING SNR: against the SNDR truth (the channel plus the burst's own
    //       noise-free EVM floor) on both TX modes; dense rungs from +10 dB, where their decision model
    //       is well conditioned and a 500 Hz group decodes (BUG-OFDM-DENSE-EVM-LOW-SNR,
    //       BUG-OFDM-FAILED-MEMBER-READING). Against the channel truth (the same on a linear TX): printed.
    //   E9  the per-carrier and MI-effective readings: decoding SNRs too, against per-carrier channel
    //       truths, so judged on a linear TX only; dense rungs from +10 dB.
    const bool linear_tx = !peak_control::enabled();
    std::printf("== judged (%s TX%s%s) ==\n", linear_tx ? "linear" : "production, peak-controlled",
                fading ? ", channel " : "", fading ? truthChannel() : "");
    for (const Family& f : fams) {
        if (only && f.name().find(only) == std::string::npos) continue;
        const std::string fam = f.name();
        const bool dense = f.mod == Modulation::QAM16 || f.mod == Modulation::QAM32 || f.mod == Modulation::QAM64;
        const bool narrow = f.mode == WaveformMode::OFDM_NARROW;
        if (!fading) {
        judge(fam, "E7 lts", 2.0, linear_tx ? 40.0 : (narrow ? 20.0 : 28.0), 1.0);
        judge(fam, "E7 vs data", 1.0, 0.0, 1.0);
        judge(fam, "E8 vs SNDR", dense ? 10.0 : -3.0, 40.0, 1.0);
        judge(fam, "E8 evm(true)", 1.0, 0.0, 1.0);
        judge(fam, "E9 carrier", linear_tx ? (dense ? 10.0 : -3.0) : 1.0, linear_tx ? 40.0 : 0.0, 1.0);
        judge(fam, "E9 effective", linear_tx ? (dense ? 10.0 : -3.0) : 1.0, linear_tx ? 40.0 : 0.0, 1.0);
        }
        // The one channel SNR (INV-SNR-SCALE-001) against the dial, wherever the meter rates it measured.
        // Rows whose true level lies inside the meter's certified range (scoreChannel); one reading's
        // scatter: the meter's (meterSigmaDb) and on a linear TX the burst's own level around the
        // table's mean (~0.5 dB, its random crest).
        const double s_meter = meterSigmaDb(narrow);
        const double s_level = linear_tx ? 0.5 : 0.0;
        judge(fam, "channel", -60.0, 80.0, 1.0, std::sqrt(s_meter * s_meter + s_level * s_level));
    }
    // The LTS pairs leave the transmitter as repeats (INV-TX-LTS-UNCLIPPED-001): the meter's noise-free
    // floor is the pair SDR, which must sit well above the meter's certified range (+40 dB).
    for (const auto& [fam, v] : g_lts_pair_sdr) {
        if (v.empty()) continue;
        const double worst = *std::min_element(v.begin(), v.end());
        const bool ok = worst >= 50.0;
        if (!ok) ++failures;
        std::printf("[%s] %s LTS pair SDR: worst %.1f dB over %zu pairs (>= 50 dB)\n", ok ? "PASS" : "FAIL",
                    fam.c_str(), worst, v.size());
    }
    truth_judge::bounds() = {g_bounds, g_bound_violations};
    truth_judge::judgeAll(check);
    std::printf("unproven groups (nothing decoded, no descriptor: channel SNRs not consumed): %d\n",
                g_unproven_groups);
    channelSpread();
    std::printf("channel bounds: %d, %d violated\n", g_bounds, g_bound_violations);
    std::printf("%s (%d failures)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}

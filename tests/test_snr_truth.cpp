// test_snr_truth.cpp - every SNR the receiver publishes for a frame, against the truth.
//
// The truth: each frame is rendered by ModemEngine (the production TX chain: peak control, the
// chirp lift, the TX filter) and scaled to the radio's peak (sim::normalizeTxBurstForHardware, the
// GUI sim's hardware TX); white noise is generated here and added. The true SNR of a span is the
// clean signal's in-band power over it (in_band::filter, the receiver's band) over the noise's own
// in-band power over the same span. Spans are located on the CLEAN signal from the transmitter's
// geometry - the training by correlation with the modulator's training sequence, the reference and
// data symbols at their offsets after it - never from the receiver's sync.
//
// For each decoded frame the table gives every published estimate beside the truth of the span it
// is defined on, and the noise reference the physical SNR implies (P_rx / (1 + physical)) against
// the noise's true in-band power: a wrong span and a wrong noise floor separate.
//
// Estimates and the spans they are defined on:
//   physical    DATA frame: its payload (data symbols); v2 control frame: its training
//               (StreamingDecoder::populateDecodeMetrics, ultra/physical_snr.hpp)
//   data-aided  the frame's data symbols (MultiCarrierDPSKDemodulator::updateDataAidedSNREstimate)
//   training    the frame's training symbols (updateTrainingSNREstimate)
// A 16-FSK frame publishes its physical and data-aided values less kMfskOverDbpskReadingDb (the
// DBPSK control scale): they are judged with it added back, and the TX level gap that constant
// stands for is measured here too (a 16-FSK payload over a DBPSK CONNECT's data span, same peak).
//
// What each estimate is certified as, and over what range (a reading outside it is printed, not judged):
//   physical    the span's CHANNEL SNR (a power ratio: the TX clip does not enter it); -10..+40 dB.
//   data-aided  the frame's DECODING SNR: it measures what the demodulator sees, the sender's clip
//               distortion included, so it is judged against the channel truth only on a linear TX
//               (CTest SnrTruthLinearTx, ULTRA_PEAK_CONTROL=0): DPSK -6..+20 dB (its ICI correction
//               saturates above), 16-FSK -12..+16 dB (the tones' image cross-talk floors it at ~28 dB).
//               On the production TX (CTest SnrTruth) it is printed beside the truth: the gap is the
//               clip's distortion (DQPSK data at h = 0 sits ~4 dB in band: BUG-DQPSK-DATA-READING-FLOOR).
//   training    -6..+16 dB: above, the rectangular-symbol fit leaves a model residual it reads as
//               noise (BUG-MCDPSK-TRAINING-SNR-CEILING; the physical covers the same span).

#include "gui/modem/modem_engine.hpp"
#include "protocol/frame_v2.hpp"
#include "psk/multi_carrier_dpsk.hpp"
#include "psk/multi_carrier_dpsk_config.hpp"
#include "ultra/in_band.hpp"
#include "ultra/logging.hpp"
#include "ultra/peak_control.hpp"
#include "ultra/tx_burst_normalization.hpp"
#include "waveform/mc_dpsk_waveform.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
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
constexpr int kCodewords = 3;
constexpr int kMcCarriers = 8;
constexpr int kMcSymbolSamples = 1024;
// 2.5 s of noise before each burst: a receiver has its idle noise floor (SpectralCarrierSense needs
// 1.4 s of blocks) before the first frame, as a station that has been listening does. 0.5 s left the
// floor to learn from the burst itself and read it -4.6 dB off at one level.
constexpr size_t kLeadSamples = 120000;
constexpr size_t kTailSamples = 240000;
constexpr size_t kFirDelay = (in_band::kTaps - 1) / 2;

int failures = 0;
void check(bool ok, const std::string& what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what.c_str());
    if (!ok) ++failures;
}

double db(double ratio) { return 10.0 * std::log10(ratio); }

// The in-band power of x, sample by sample (the reference FIR from rest over the whole signal); the
// mean over [b, e) of the input span is the mean over [b + delay, e + delay) here.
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

// One transmission on the air: the clean signal (lead-in silence, the burst at the radio's peak, a
// silent tail), the noise added to it, and their sum the receiver hears.
struct Air {
    std::vector<float> clean, noise, heard;
    std::vector<double> clean_sq, noise_sq, heard_sq;
    double s(const Span& sp) const { return spanMean(clean_sq, sp.begin, sp.end); }
    double n(const Span& sp) const { return spanMean(noise_sq, sp.begin, sp.end); }
    double p(const Span& sp) const { return spanMean(heard_sq, sp.begin, sp.end); }
    double trueSnrDb(const Span& sp) const { return db(s(sp) / n(sp)); }
};

Air onAir(std::vector<float> burst, float noise_db, std::mt19937& rng) {
    sim::normalizeTxBurstForHardware(burst, kRadioPeak);
    Air a;
    a.clean.assign(kLeadSamples, 0.0f);
    a.clean.insert(a.clean.end(), burst.begin(), burst.end());
    a.clean.insert(a.clean.end(), kTailSamples, 0.0f);
    const double frac = in_band::noiseBandwidthHz() / 24000.0;
    const double rms = kReferenceRms * std::pow(10.0, noise_db / 20.0);
    std::normal_distribution<float> g(0.0f, static_cast<float>(rms / std::sqrt(frac)));
    a.noise.resize(a.clean.size());
    for (float& v : a.noise) v = g(rng);
    a.heard.resize(a.clean.size());
    for (size_t i = 0; i < a.clean.size(); ++i) a.heard[i] = a.clean[i] + a.noise[i];
    a.clean_sq = inBandSquares(a.clean);
    a.noise_sq = inBandSquares(a.noise);
    a.heard_sq = inBandSquares(a.heard);
    if (std::getenv("TRUTH_NOISE_CHECK")) {
        const Span lead{in_band::kFillSamples, kLeadSamples - 200};
        std::printf("  noise check: lead in-band noise %+.3f dB vs nominal\n", db(a.n(lead) / (rms * rms)));
    }
    return a;
}

// The burst's active span on the clean signal (first and last sample above 1e-4 of the peak).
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

// MC-DPSK frame geometry from the transmitter's config.
struct McGeometry {
    size_t chirp = 0, training = 0, reference = 0;
    Samples training_wave;
};

McGeometry mcGeometry(const MultiCarrierDPSKConfig& cfg) {
    MultiCarrierDPSKModulator m(cfg);
    McGeometry g;
    g.training = static_cast<size_t>(cfg.training_symbols * cfg.samples_per_symbol);
    g.reference = static_cast<size_t>(cfg.samples_per_symbol);
    g.chirp = m.generatePreamble().size() - g.training - g.reference;
    g.training_wave = m.generateTrainingSequence();
    return g;
}

// The training's first sample on the clean signal: the normalized correlation peak with the
// modulator's training sequence, searched around the active start plus the chirp span.
size_t locateTraining(const Air& a, const McGeometry& g) {
    const Span act = activeSpan(a.clean);
    const size_t expect = act.begin + g.chirp;
    const size_t radius = 2048;
    const size_t lo = expect > radius ? expect - radius : 0;
    const size_t hi = std::min(expect + radius, a.clean.size() - g.training_wave.size());
    double ref_e = 0.0;
    for (float v : g.training_wave) ref_e += static_cast<double>(v) * v;
    size_t best = expect;
    double best_c = -1.0;
    for (size_t off = lo; off < hi; ++off) {
        double c = 0.0, e = 0.0;
        for (size_t i = 0; i < g.training_wave.size(); ++i) {
            const double x = a.clean[off + i];
            c += x * g.training_wave[i];
            e += x * x;
        }
        const double nc = (e > 0.0) ? std::fabs(c) / std::sqrt(e * ref_e) : 0.0;
        if (nc > best_c) {
            best_c = nc;
            best = off;
        }
    }
    if (best_c < 0.9) {
        std::printf("    training located at %zu with correlation %.3f only\n", best, best_c);
    }
    return best;
}

// One published estimate against its truth.
struct Row {
    std::string family, estimate, frame;
    double noise_db = 0.0, truth_db = 0.0, published_db = 0.0, noise_ref_err_db = NAN;
};
std::vector<Row> rows;

void addRow(const std::string& family, const std::string& estimate, const std::string& frame,
            double noise_db, double truth_db, double published_db, double noise_ref_err_db = NAN) {
    rows.push_back({family, estimate, frame, noise_db, truth_db, published_db, noise_ref_err_db});
    std::printf("  %-22s %-11s %-6s noise %+6.1f  truth %+7.2f  published %+7.2f  err %+6.2f",
                family.c_str(), estimate.c_str(), frame.c_str(), noise_db, truth_db, published_db,
                published_db - truth_db);
    if (std::isfinite(noise_ref_err_db)) std::printf("  noise ref %+5.2f dB", noise_ref_err_db);
    std::printf("\n");
}

// The noise reference a physical SNR implies, against the noise's true power over that span.
double noiseRefErrDb(const Air& a, const Span& sp, double physical_db) {
    const double nref = a.p(sp) / (1.0 + std::pow(10.0, physical_db / 10.0));
    return db(nref / a.n(sp));
}

std::vector<DecodeResult> receive(ModemEngine& rx, const std::vector<float>& heard) {
    std::vector<DecodeResult> out;
    rx.setDecodeObserver([&](const DecodeResult& r) {
        if (r.success) out.push_back(r);
    });
    constexpr size_t kChunk = 960;
    for (size_t i = 0; i < heard.size(); i += kChunk) {
        rx.feedAudio(heard.data() + i, std::min(kChunk, heard.size() - i));
        rx.processRxBuffer();
    }
    rx.setDecodeObserver(nullptr);
    return out;
}

// ----------------------------------------------------------------------------------------------
// MC-DPSK

struct McPair {
    ModemEngine tx, rx;
    explicit McPair(Modulation mod) {
        for (ModemEngine* e : {&tx, &rx}) e->setLogPrefix(e == &tx ? "TX" : "RX");
        tx.setLocalCallsign(kLocal);
        rx.setLocalCallsign(kPeer);
        rx.setSynchronousMode(true);
        for (ModemEngine* e : {&tx, &rx}) {
            e->joinConnectedSession(WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_4);
            e->setCarrierLdpcInterleaver(true);
        }
        tx.setMcDpskSessionAddresses(v2::hashCallsign(kLocal), v2::hashCallsign(kPeer));
        rx.setMcDpskSessionAddresses(v2::hashCallsign(kPeer), v2::hashCallsign(kLocal));
        for (ModemEngine* e : {&tx, &rx}) {
            e->crossConnectedWaveform(WaveformMode::MC_DPSK, mod, CodeRate::R1_4, kCodewords,
                                      kMcCarriers, kMcSymbolSamples);
        }
    }
};

// The data span of a DBPSK CONNECT, for the 16-FSK scale check: in-band power over the radio's
// peak, noise-free.
double connectDataPowerDb() {
    ModemEngine tx;
    tx.setLocalCallsign(kLocal);
    std::mt19937 rng(1);
    const Air a = onAir(tx.transmit(v2::ConnectFrame::makeConnect(kLocal, kPeer, 0xFF, 0x00).serialize()),
                        -200.0f, rng);
    const McGeometry g = mcGeometry(tx.mcDpskConfig());
    const size_t t0 = locateTraining(a, g);
    const Span data{t0 + g.training + g.reference, activeSpan(a.clean).end - g.reference};
    return db(a.s(data));
}

void runConnect(float noise_db, int frames, std::mt19937& rng) {
    for (int k = 0; k < frames; ++k) {
        ModemEngine tx;
        tx.setLogPrefix("TX");
        tx.setLocalCallsign(kLocal);
        const Air a = onAir(tx.transmit(v2::ConnectFrame::makeConnect(kLocal, kPeer, 0xFF, 0x00).serialize()),
                            noise_db, rng);
        const McGeometry g = mcGeometry(tx.mcDpskConfig());
        const size_t t0 = locateTraining(a, g);
        const Span training{t0, t0 + g.training};
        const Span data{t0 + g.training + g.reference, activeSpan(a.clean).end - g.reference};
        ModemEngine rx;
        rx.setLogPrefix("RX");
        rx.setSynchronousMode(true);
        rx.setLocalCallsign(kPeer);
        for (const DecodeResult& r : receive(rx, a.heard)) {
            if (r.frame_type != v2::FrameType::CONNECT) continue;
            const std::string fam = "CONNECT DBPSK";
            if (r.has_physical_snr_db) {
                addRow(fam, "physical", "train", noise_db, a.trueSnrDb(training), r.physical_snr_db,
                       noiseRefErrDb(a, training, r.physical_snr_db));
            }
            if (r.has_mcdpsk_training_snr_db) {
                addRow(fam, "training", "train", noise_db, a.trueSnrDb(training), r.mcdpsk_training_snr_db);
            }
            if (r.has_mcdpsk_data_aided_snr_db) {
                addRow(fam, "data-aided", "data", noise_db, a.trueSnrDb(data), r.mcdpsk_data_aided_snr_db);
            }
        }
    }
}

void runMcDpskBurst(Modulation mod, float noise_db, int bursts, std::mt19937& rng) {
    const bool mfsk = isMfskModulation(mod);
    const float scale = mfsk ? kMfskOverDbpskReadingDb : 0.0f;
    const std::string fam = std::string("MC-DPSK DATA ") + modulationToString(mod);
    for (int b = 0; b < bursts; ++b) {
        McPair p(mod);
        const uint16_t base = static_cast<uint16_t>(300 + 10 * b);
        std::vector<Bytes> sent;
        for (int i = 0; i < 3; ++i) {
            auto f = v2::DataFrame::makeData(kLocal, kPeer, static_cast<uint16_t>(base + i),
                                             Bytes(40, static_cast<uint8_t>(0x41 + i + 3 * b)));
            f.flags |= (i < 2) ? v2::Flags::MORE_FRAG : (v2::Flags::FINAL | v2::Flags::PHYSICAL_BURST_END);
            sent.push_back(f.serialize());
        }
        const Air a = onAir(p.tx.transmitBurst(sent, static_cast<uint16_t>(3 + b)), noise_db, rng);
        const McGeometry g = mcGeometry(p.tx.mcDpskConfig());
        MCDPSKWaveform wf(p.tx.mcDpskConfig());
        wf.configure(mod, CodeRate::R1_4);
        const size_t data_len = static_cast<size_t>(wf.getDataOnlySamplesForCompactFrame(kCodewords));
        const size_t t0 = locateTraining(a, g);
        const Span training{t0, t0 + g.training};
        std::vector<Span> payload;
        for (size_t i = 0; i < 3; ++i) {
            const size_t d0 = t0 + g.training + g.reference + i * data_len;
            payload.push_back({d0, d0 + data_len});
        }
        // The layout's own check: the last frame ends where the burst's audio ends.
        const Span act = activeSpan(a.clean);
        const long long overhang = static_cast<long long>(act.end) - static_cast<long long>(payload[2].end);
        if (overhang < -static_cast<long long>(g.reference) || overhang > 4 * static_cast<long long>(g.reference)) {
            check(false, fam + ": the burst's last frame ends at its audio's end (off by " +
                             std::to_string(overhang) + " samples)");
        }
        for (const DecodeResult& r : receive(p.rx, a.heard)) {
            if (!v2::isDataFrame(r.frame_type)) continue;
            const auto frame = v2::DataFrame::deserialize(r.frame_data);
            if (!frame || frame->seq < base || frame->seq >= base + 3) continue;
            const size_t i = frame->seq - base;
            const std::string which = i == 0 ? "first" : "cont" + std::to_string(i);
            if (r.has_physical_snr_db) {
                addRow(fam, "physical", which, noise_db, a.trueSnrDb(payload[i]), r.physical_snr_db + scale,
                       noiseRefErrDb(a, payload[i], r.physical_snr_db + scale));
            }
            if (r.has_mcdpsk_data_aided_snr_db) {
                addRow(fam, "data-aided", which, noise_db, a.trueSnrDb(payload[i]),
                       r.mcdpsk_data_aided_snr_db + scale);
            }
            if (i == 0 && r.has_mcdpsk_training_snr_db) {
                addRow(fam, "training", which, noise_db, a.trueSnrDb(training), r.mcdpsk_training_snr_db);
            }
        }
    }
}

// A 16-FSK payload's in-band power over a DBPSK CONNECT's data span at the same peak: the TX level
// gap kMfskOverDbpskReadingDb stands for.
void mfskScale() {
    std::mt19937 rng(2);
    McPair p(Modulation::MFSK16);
    std::vector<Bytes> sent;
    for (int i = 0; i < 3; ++i) {
        auto f = v2::DataFrame::makeData(kLocal, kPeer, static_cast<uint16_t>(900 + i),
                                         Bytes(40, static_cast<uint8_t>(0x61 + i)));
        f.flags |= (i < 2) ? v2::Flags::MORE_FRAG : (v2::Flags::FINAL | v2::Flags::PHYSICAL_BURST_END);
        sent.push_back(f.serialize());
    }
    const Air a = onAir(p.tx.transmitBurst(sent, 9), -200.0f, rng);
    const McGeometry g = mcGeometry(p.tx.mcDpskConfig());
    MCDPSKWaveform wf(p.tx.mcDpskConfig());
    wf.configure(Modulation::MFSK16, CodeRate::R1_4);
    const size_t data_len = static_cast<size_t>(wf.getDataOnlySamplesForCompactFrame(kCodewords));
    const size_t t0 = locateTraining(a, g);
    const Span payload{t0 + g.training + g.reference, t0 + g.training + g.reference + 3 * data_len};
    const double gap = db(a.s(payload)) - connectDataPowerDb();
    std::printf("16-FSK payload over the DBPSK CONNECT's data span, same peak: %+.2f dB "
                "(kMfskOverDbpskReadingDb %.2f)\n", gap, kMfskOverDbpskReadingDb);
}

// ----------------------------------------------------------------------------------------------

// Mean error (published - truth) of one estimate per noise level, judged where the mean truth lies
// in [lo, hi].
void judge(const std::string& family, const std::string& estimate, double lo, double hi, double tol) {
    std::map<double, std::vector<const Row*>> by_level;
    for (const Row& r : rows) {
        if (r.family == family && r.estimate == estimate) by_level[r.noise_db].push_back(&r);
    }
    for (const auto& [noise, rs] : by_level) {
        double t = 0.0, e = 0.0, e2 = 0.0;
        for (const Row* r : rs) {
            t += r->truth_db;
            e += r->published_db - r->truth_db;
            e2 += (r->published_db - r->truth_db) * (r->published_db - r->truth_db);
        }
        const double n = static_cast<double>(rs.size());
        t /= n;
        e /= n;
        const double sd = std::sqrt(std::max(0.0, e2 / n - e * e));
        char buf[200];
        std::snprintf(buf, sizeof(buf), "%s %s at truth %+.1f dB: mean error %+.2f dB (sd %.2f, %zu frames)",
                      family.c_str(), estimate.c_str(), t, e, sd, rs.size());
        if (t < lo || t > hi) {
            std::printf("[----] %s - outside [%+.0f, %+.0f], not judged\n", buf, lo, hi);
            continue;
        }
        check(std::fabs(e) <= tol, std::string(buf) + " within " + std::to_string(tol).substr(0, 3));
    }
}

}  // namespace

int main() {
    setLogLevel(std::getenv("TRUTH_VERBOSE") ? LogLevel::INFO : LogLevel::WARN);
    std::mt19937 rng(20261211);
    const float levels[] = {-30.0f, -20.0f, -10.0f, -4.0f, 2.0f, 8.0f, 12.0f};

    std::printf("== CONNECT (v2, DBPSK control) ==\n");
    for (float noise : levels) runConnect(noise, 3, rng);
    for (Modulation mod : {Modulation::DBPSK, Modulation::DQPSK, Modulation::MFSK16,
                           Modulation::MFSK16_FAST}) {
        std::printf("== MC-DPSK DATA %s ==\n", modulationToString(mod));
        for (float noise : levels) runMcDpskBurst(mod, noise, 2, rng);
    }
    mfskScale();

    // The data-aided readings are the channel's only on a linear TX: on the production TX they carry
    // the clip, and are printed (an empty range) beside the truth.
    const bool linear_tx = !peak_control::enabled();
    std::printf("== judged (%s TX) ==\n", linear_tx ? "linear" : "production, peak-controlled");
    judge("CONNECT DBPSK", "physical", -6.0, 40.0, 1.0);
    judge("CONNECT DBPSK", "training", -6.0, 16.0, 1.0);
    judge("CONNECT DBPSK", "data-aided", linear_tx ? -6.0 : 1.0, linear_tx ? 20.0 : 0.0, 1.0);
    for (const char* m : {"DBPSK", "DQPSK", "16FSK", "16FSK-F"}) {
        const std::string fam = std::string("MC-DPSK DATA ") + m;
        const bool fsk = std::string(m).find("FSK") != std::string::npos;
        judge(fam, "physical", -10.0, 40.0, 1.0);
        if (fsk) {
            judge(fam, "data-aided", -12.0, 16.0, 1.0);  // 16-FSK is constant envelope: never clipped
        } else {
            judge(fam, "data-aided", linear_tx ? -6.0 : 1.0, linear_tx ? 20.0 : 0.0, 1.0);
        }
        judge(fam, "training", -6.0, 16.0, 1.0);
    }
    std::printf("%s (%d failures)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}

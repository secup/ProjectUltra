// test_snr_truth.cpp - every SNR the receiver publishes for a frame, against the truth.
//
// The truth: each frame is rendered by ModemEngine (the production TX chain: peak control, the
// chirp lift, the TX filter) and scaled to the radio's peak (radio::normalizeTxBurstForHardware, the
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
// A 16-FSK frame publishes its physical and data-aided values less snr_scale::kMfskOverDbpskReadingDb (the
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
//   training    -6..+10 dB: the rectangular-symbol fit leaves a model residual it reads as noise
//               (BUG-MCDPSK-TRAINING-SNR-CEILING; the physical covers the same span), on some frames
//               a ceiling F ~16.8 dB: published = -10 log10(10^(-x/10) + 10^(-F/10)) stays within
//               1 dB of x only for x <= F - 5.87 = 10.9 dB (at 15.7 dB a frame read 13.4).

#include "truth_judge.hpp"
#include "gui/modem/modem_engine.hpp"
#include "protocol/frame_v2.hpp"
#include "psk/multi_carrier_dpsk.hpp"
#include "psk/multi_carrier_dpsk_config.hpp"
#include "ultra/dsp.hpp"
#include "ultra/in_band.hpp"
#include "ultra/logging.hpp"
#include "ultra/peak_control.hpp"
#include "phy/core/snr_scale.hpp"
#include "ota_channel_core/models.hpp"
#include "ultra/tx_burst_normalization.hpp"
#include "waveform/mc_dpsk_waveform.hpp"
#include "waveform/tone_burst_ack/tone_burst_constants.hpp"
#include "waveform/tone_burst_ack/tone_burst_encoder.hpp"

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
// TRUTH_CHANNEL=good|moderate|poor: the burst crosses an ITU-R F.1487 Watterson channel (its own
// noise and CFO off: the test adds its noise after it) before the noise. A span's truths then carry the
// fade the span saw: its received power is the faded signal's.
// TRUTH_REPEAT=k (1..10): k times the frames per level and family, for the fading runs, where frames
// near a family's decode floor decode one time in three and a cell can hold one frame.
int truthRepeat() {
    const char* e = std::getenv("TRUTH_REPEAT");
    const int k = e ? std::atoi(e) : 1;
    return std::clamp(k, 1, 10);
}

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
    double p(const Span& sp) const { return spanMean(heard_sq, sp.begin, sp.end); }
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
    double model_sd_db = NAN;  // the reading's own modelled sampling error (ChannelSnr::sd_db)
};
std::vector<Row> rows;

void addRow(const std::string& family, const std::string& estimate, const std::string& frame,
            double noise_db, double truth_db, double published_db, double noise_ref_err_db = NAN,
            double model_sd_db = NAN) {
    rows.push_back({family, estimate, frame, noise_db, truth_db, published_db, noise_ref_err_db, model_sd_db});
    std::printf("  %-22s %-11s %-6s noise %+6.1f  truth %+7.2f  published %+7.2f  err %+6.2f",
                family.c_str(), estimate.c_str(), frame.c_str(), noise_db, truth_db, published_db,
                published_db - truth_db);
    if (std::isfinite(noise_ref_err_db)) std::printf("  noise ref %+5.2f dB", noise_ref_err_db);
    if (std::isfinite(model_sd_db)) std::printf("  sd %.2f", model_sd_db);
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

// The channel SNR's truth over a span: the dial (INV-SNR-SCALE-001) - the transmitter's peak power
// A^2/2 over the noise's own in-band power there, less snr_scale::kPepOverChannelDb - plus, on a
// fading channel, the fade the span saw (the channel SNR is what the span received).
double dialTruthDb(const Air& a, const Span& sp) {
    return db(0.5 * static_cast<double>(kRadioPeak) * kRadioPeak / a.n(sp)) - snr_scale::kPepOverChannelDb +
           a.fadeDb(sp);
}

// A frame's channel SNR against the dial. Every frame's estimate is scored, whatever its status: a
// frame whose TRUE level lies inside its estimator's certified range is a "channel" row (judged), one
// outside it a "channel(out)" row (printed). Classifying by the reading instead would keep, near an
// edge, only the frames that read inside the range - a biased sample (snr_scale.hpp, ChannelSnr). A
// bound (the reading outside the range) must hold within `bound_tol` (1 dB) of its value, boundDb(): the
// range's edge widened to the reading's own two-sigma limit (a frame just inside the range reads outside
// it that often, and a power ratio near its floor errs far lower in dB than higher).
int g_bounds = 0, g_bound_violations = 0;
void scoreChannel(const std::string& fam, const std::string& which, double noise_db, const Air& a,
                  const Span& sp, const snr_scale::ChannelSnr& c, double bound_tol = 1.0) {
    const double truth = dialTruthDb(a, sp);
    if (!c.estimated()) return;
    const bool inside = truth >= c.lo_db && truth <= c.hi_db;
    addRow(fam, inside ? "channel" : "channel(out)", which, noise_db, truth, c.db, NAN, c.sd_db);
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
        if (std::getenv("TRUTH_DIAG")) {
            // The noise realization against its power (the noise's own law, not the receiver): the
            // lead the receiver's floor learns and the training span the physical SNR reads.
            const double n0 = std::pow(kReferenceRms * std::pow(10.0, noise_db / 20.0), 2.0);
            const Span lead{in_band::kFillSamples, kLeadSamples - 200};
            std::printf("  diag CONNECT noise %+.0f k %d: train [%zu,%zu) n/N0 %+.2f dB, lead n/N0 %+.2f dB\n",
                        noise_db, k, training.begin, training.end, db(a.n(training) / n0), db(a.n(lead) / n0));
            // The burst's silent stretches before its training (the receiver's inter-chirp gap among
            // them): the noise realization there, and the faded signal leaking in (delay spread).
            const float thr = 1e-4f * kRadioPeak;
            size_t i = kLeadSamples;
            while (i < training.begin) {
                while (i < training.begin && std::fabs(a.clean[i]) > thr) ++i;
                size_t j = i;
                while (j < training.begin && std::fabs(a.clean[j]) <= thr) ++j;
                if (j - i >= 2000) {
                    const Span gap{i + 960, j};
                    const double f = a.faded_sq.empty() ? 0.0 : spanMean(a.faded_sq, gap.begin, gap.end);
                    std::printf("    gap [%zu,%zu) n/N0 %+.2f dB, heard/N0 %+.2f dB, faded leak/N0 %.1f dB\n",
                                gap.begin, gap.end, db(a.n(gap) / n0), db(a.p(gap) / n0), db(f / n0));
                }
                i = j;
            }
        }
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
            scoreChannel(fam, "train", noise_db, a, training, r.channel_snr);
        }
    }
}

// The same call's retry: the M-FSK CONNECT (ModemEngine::armHandshakeFrameEncoding), one R1/2
// codeword over 16-FSK in the DBPSK CONNECT's span. The receiver decodes it after the DBPSK attempt
// fails (decodeHandshakeMfskFrame); its physical is read on its 16-FSK payload, and below the
// physical's range its data-aided reading carries the channel SNR.
void runConnectMfsk(float noise_db, int frames, std::mt19937& rng) {
    const std::string fam = "CONNECT 16FSK";
    for (int k = 0; k < frames; ++k) {
        ModemEngine tx;
        tx.setLogPrefix("TX");
        tx.setLocalCallsign(kLocal);
        const Bytes connect = v2::ConnectFrame::makeConnect(kLocal, kPeer, 0xFF, 0x00).serialize();
        (void)tx.transmit(connect);  // the first CONNECT; the next one is the M-FSK retry
        const Air a = onAir(tx.transmit(connect), noise_db, rng);
        const McGeometry g = mcGeometry(tx.mcDpskConfig());
        const size_t t0 = locateTraining(a, g);
        const Span payload{t0 + g.training + g.reference, activeSpan(a.clean).end - g.reference};
        ModemEngine rx;
        rx.setLogPrefix("RX");
        rx.setSynchronousMode(true);
        rx.setLocalCallsign(kPeer);
        for (const DecodeResult& r : receive(rx, a.heard)) {
            if (r.frame_type != v2::FrameType::CONNECT) continue;
            check(r.handshake_mfsk, fam + ": the retry decoded as the M-FSK handshake frame");
            check(r.decoded_mcdpsk_mod == Modulation::MFSK16,
                  fam + ": the frame reports its own constellation (16-FSK), not the waveform's");
            if (r.has_physical_snr_db) {
                addRow(fam, "physical", "data", noise_db, a.trueSnrDb(payload),
                       r.physical_snr_db + snr_scale::kMfskOverDbpskReadingDb,
                       noiseRefErrDb(a, payload, r.physical_snr_db + snr_scale::kMfskOverDbpskReadingDb));
            }
            if (r.has_mcdpsk_data_aided_snr_db) {
                addRow(fam, "data-aided", "data", noise_db, a.trueSnrDb(payload),
                       r.mcdpsk_data_aided_snr_db + snr_scale::kMfskOverDbpskReadingDb);
            }
            scoreChannel(fam, "data", noise_db, a, payload, r.channel_snr);
        }
    }
}

// The 500 Hz handshake profile (setNarrowbandControl: a station whose operator chose 500 Hz, or a
// call that heard a narrowband chirp): its CONNECT, DBPSK on 4 carriers behind the 1 s narrowband
// chirp, from a linear transmitter.
McGeometry narrowGeometry(const ModemEngine& tx) {
    MultiCarrierDPSKConfig cfg = mc_dpsk_presets::narrowband();
    cfg.bits_per_symbol = tx.mcDpskConfig().bits_per_symbol;  // WaveformFactory::createNarrowbandMCDPSK
    return mcGeometry(cfg);
}

Air narrowConnect(ModemEngine& tx, uint8_t tag, float noise_db, std::mt19937& rng) {
    tx.setLocalCallsign(kLocal);
    tx.setNarrowbandControl(true);
    return onAir(tx.transmit(v2::ConnectFrame::makeConnect(kLocal, kPeer, 0xFF, tag).serialize()), noise_db, rng);
}

void runConnectNarrow(float noise_db, int frames, std::mt19937& rng) {
    for (int k = 0; k < frames; ++k) {
        ModemEngine tx;
        tx.setLogPrefix("TX");
        const Air a = narrowConnect(tx, 0x00, noise_db, rng);
        const McGeometry g = narrowGeometry(tx);
        const size_t t0 = locateTraining(a, g);
        const Span training{t0, t0 + g.training};
        ModemEngine rx;
        rx.setLogPrefix("RX");
        rx.setSynchronousMode(true);
        rx.setLocalCallsign(kPeer);
        for (const DecodeResult& r : receive(rx, a.heard)) {
            if (r.frame_type != v2::FrameType::CONNECT) continue;
            const std::string fam = "CONNECT DBPSK 500Hz";
            if (r.has_physical_snr_db) {
                addRow(fam, "physical", "train", noise_db, a.trueSnrDb(training), r.physical_snr_db,
                       noiseRefErrDb(a, training, r.physical_snr_db));
            }
            if (r.has_mcdpsk_training_snr_db) {
                addRow(fam, "training", "train", noise_db, a.trueSnrDb(training), r.mcdpsk_training_snr_db);
            }
            scoreChannel(fam, "train", noise_db, a, training, r.channel_snr);
        }
    }
}

void runMcDpskBurst(Modulation mod, float noise_db, int bursts, std::mt19937& rng) {
    const bool mfsk = isMfskModulation(mod);
    const float scale = mfsk ? snr_scale::kMfskOverDbpskReadingDb : 0.0f;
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
            scoreChannel(fam, which, noise_db, a, payload[i], r.channel_snr);
        }
    }
}

// A 16-FSK payload's in-band power over a DBPSK CONNECT's data span at the same peak: the TX level
// gap snr_scale::kMfskOverDbpskReadingDb stands for.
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
                "(kMfskOverDbpskReadingDb %.2f)\n", gap, snr_scale::kMfskOverDbpskReadingDb);
}

// ---- span levels: every MC-DPSK span's in-band power below the transmitter's peak power ----
// level = 10 log10(P_inband(span) / (A_peak^2 / 2)), A_peak the radio's peak (kRadioPeak): the
// in-band SNR a span reads is the peak-referenced channel SNR plus this (<= 0). Noise-free renders of
// the production TX; the envelope column is the burst's analytic-signal peak over its sample peak
// (what an SSB transmitter's ALC sees against what the TX normalizes).
// The burst's analytic-signal (RF envelope) peak over its sample peak, inside its active span less
// `edge` samples at each end (the Hilbert transform of a burst's start and end transients is not what
// an SSB transmitter's ALC sees after its own filter); also where the envelope peaks.
struct EnvelopePeak { double over_db = NAN; double at_frac = NAN; };
// ssb: band-limit the analytic signal to 300-2700 Hz first (an SSB transmitter's filter before its
// ALC); otherwise the whole positive band.
EnvelopePeak envelopeOverSamplePeak(const std::vector<float>& x, const Span& act, size_t edge,
                                    bool ssb = false) {
    size_t nfft = 1;
    while (nfft < x.size()) nfft <<= 1;
    std::vector<Complex> a(nfft, Complex(0.0f, 0.0f)), A(nfft);
    for (size_t i = 0; i < x.size(); ++i) a[i] = Complex(x[i], 0.0f);
    FFT fft(nfft);
    fft.forward(a.data(), A.data());
    for (size_t k = 1; k < nfft / 2; ++k) A[k] *= 2.0f;  // analytic: positive frequencies doubled
    for (size_t k = nfft / 2 + 1; k < nfft; ++k) A[k] = Complex(0.0f, 0.0f);
    if (ssb) {
        const double df = 48000.0 / static_cast<double>(nfft);
        for (size_t k = 0; k <= nfft / 2; ++k) {
            const double f = df * static_cast<double>(k);
            if (f < 300.0 || f > 2700.0) A[k] = Complex(0.0f, 0.0f);
        }
    }
    fft.inverse(A.data(), a.data());
    double env = 0.0, smp = 0.0;
    size_t at = act.begin;
    for (size_t i = act.begin + edge; i + edge < act.end; ++i) {
        const double e = std::abs(a[i]);
        if (e > env) { env = e; at = i; }
        smp = std::max(smp, static_cast<double>(std::fabs(x[i])));
    }
    EnvelopePeak r;
    if (smp > 0.0) {
        r.over_db = 20.0 * std::log10(env / smp);
        r.at_frac = static_cast<double>(at - act.begin) / static_cast<double>(act.end - act.begin);
    }
    return r;
}

double levelBelowPeakDb(const Air& a, const Span& sp) {
    return db(a.s(sp) / (0.5 * kRadioPeak * kRadioPeak));
}

// One kind of span, measured on several noise-free renders (different payloads).
// Each span's measured level, judged against the one-scale table (phy/core/snr_scale.hpp) it calibrates.
struct LevelStat {
    std::vector<double> v;
    snr_scale::SpanId id;
    double env_db = 0.0, ssb_env_db = 0.0;
    int n_env = 0;
};
std::map<std::string, LevelStat> g_levels;
void noteLevel(const std::string& kind, double db_below_peak, const snr_scale::SpanId& id) {
    auto& st = g_levels[kind];
    st.v.push_back(db_below_peak);
    st.id = id;
}

// The tone-burst ACK's staircase (tone_burst_constants.hpp) was measured with the encoder's ACK
// (peak kToneAmplitude) in noise sized from the reference RMS (tools/measure_ack_staircase); on the
// air the ACK leaves at the radio's peak, through the TX filter. The dial D at which it has the
// sweep's ACK-to-noise ratio at sweep SNR S: D - S = 10 log10(P_sweep / ref^2) - kPep - level(ACK).
// The staircase converts with snr_scale::kAckSweepToDialDb (INV-SNR-SCALE-001, 2026-12-11).
void toneAckSweepToDial() {
    namespace tba = waveform::tone_burst_ack;
    std::mt19937 rng(9);
    std::vector<double> d_minus_s;
    for (uint8_t k = 0; k < 4; ++k) {
        tba::ToneBurstAckPayload pay;
        pay.group_seq = static_cast<uint8_t>(5 + 11 * k);
        pay.frame_mask = static_cast<uint16_t>(0x1234u * (k + 1));
        ModemEngine tx;
        const Air a = onAir(tx.transmitToneBurstAck(pay, tba::kBaselineSymbolMs), -200.0f, rng);
        const double level = levelBelowPeakDb(a, activeSpan(a.clean));
        tba::ToneBurstEncoder enc;  // the sweep's ACK: the wideband plan, two subbands
        std::vector<float> raw(kLeadSamples, 0.0f);
        const auto burst = enc.encode(pay, tba::kBaselineSymbolMs);
        raw.insert(raw.end(), burst.begin(), burst.end());
        raw.resize(raw.size() + kTailSamples, 0.0f);
        const Span ract = activeSpan(raw);
        const double p_sweep = spanMean(inBandSquares(raw), ract.begin, ract.end);
        d_minus_s.push_back(db(p_sweep / (kReferenceRms * kReferenceRms)) - snr_scale::kPepOverChannelDb - level);
        if (k == 0) {
            std::printf("  tone ACK: %.2f dB under the radio's peak; the sweep's ACK %.2f dB over the reference\n",
                        level, db(p_sweep / (kReferenceRms * kReferenceRms)));
        }
    }
    double m = 0.0;
    for (double v : d_minus_s) m += v;
    m /= static_cast<double>(d_minus_s.size());
    std::printf("  tone ACK sweep axis -> dial: %+.2f dB (kAckSweepToDialDb %+.2f)\n", m,
                snr_scale::kAckSweepToDialDb);
    check(std::fabs(m - snr_scale::kAckSweepToDialDb) <= 0.1,
          "the tone ACK staircase's sweep axis sits kAckSweepToDialDb over the dial (within 0.1 dB)");
}

void spanLevels() {
    std::mt19937 rng(5);
    for (int k = 0; k < 4; ++k) {
        ModemEngine tx;
        tx.setLocalCallsign(kLocal);
        const Air a = onAir(tx.transmit(v2::ConnectFrame::makeConnect(kLocal, kPeer, 0xFF,
                                        static_cast<uint8_t>(k)).serialize()), -200.0f, rng);
        const McGeometry g = mcGeometry(tx.mcDpskConfig());
        const size_t t0 = locateTraining(a, g);
        const Span act = activeSpan(a.clean);
        using SS = snr_scale::Span;
        noteLevel("MC-DPSK chirp (CONNECT)", levelBelowPeakDb(a, {act.begin, act.begin + g.chirp}),
                  {SS::McDpskChirp, Modulation::DBPSK, CodeRate::AUTO, true});
        noteLevel("CONNECT training", levelBelowPeakDb(a, {t0, t0 + g.training}),
                  {SS::McDpskTraining, Modulation::DBPSK, CodeRate::AUTO, true});
        // The CONNECT's data span is not a physical-SNR span (a control frame's is its training): printed.
        noteLevel("CONNECT data", levelBelowPeakDb(a, {t0 + g.training + g.reference, act.end - g.reference}),
                  {SS::McDpskPayload, Modulation::DBPSK, CodeRate::AUTO, true});
        // The same call's retry: the M-FSK CONNECT (ModemEngine::armHandshakeFrameEncoding), whose
        // physical is read on its 16-FSK payload.
        const Air r = onAir(tx.transmit(v2::ConnectFrame::makeConnect(kLocal, kPeer, 0xFF,
                                        static_cast<uint8_t>(k)).serialize()), -200.0f, rng);
        const size_t rt0 = locateTraining(r, g);
        const Span ract = activeSpan(r.clean);
        noteLevel("M-FSK CONNECT training", levelBelowPeakDb(r, {rt0, rt0 + g.training}),
                  {SS::McDpskTraining, Modulation::MFSK16, CodeRate::AUTO, true});
        noteLevel("M-FSK CONNECT payload", levelBelowPeakDb(r, {rt0 + g.training + g.reference, ract.end - g.reference}),
                  {SS::McDpskPayload, Modulation::MFSK16, CodeRate::AUTO, true});
        if (k == 0) {
            std::printf("  M-FSK CONNECT: %zu samples active (the DBPSK CONNECT %zu), training at %zu\n",
                        ract.end - ract.begin, act.end - act.begin, rt0 - ract.begin);
        }
    }
    // The 500 Hz handshake profile: a linear TX, so each burst's own crest sets its levels - more
    // renders, and the table holds their mean.
    for (int k = 0; k < 12; ++k) {
        ModemEngine tx;
        const Air a = narrowConnect(tx, static_cast<uint8_t>(k), -200.0f, rng);
        const McGeometry g = narrowGeometry(tx);
        const size_t t0 = locateTraining(a, g);
        const Span act = activeSpan(a.clean);
        using SS = snr_scale::Span;
        snr_scale::SpanId chirp{SS::McDpskChirp, Modulation::DBPSK, CodeRate::AUTO, true, true};
        snr_scale::SpanId train{SS::McDpskTraining, Modulation::DBPSK, CodeRate::AUTO, true, true};
        snr_scale::SpanId data{SS::McDpskPayload, Modulation::DBPSK, CodeRate::AUTO, true, true};
        noteLevel("MC-DPSK chirp (500 Hz CONNECT)", levelBelowPeakDb(a, {act.begin, act.begin + g.chirp}), chirp);
        noteLevel("500 Hz CONNECT training", levelBelowPeakDb(a, {t0, t0 + g.training}), train);
        noteLevel("500 Hz CONNECT data", levelBelowPeakDb(a, {t0 + g.training + g.reference, act.end - g.reference}),
                  data);
        if (k == 0) {
            std::printf("  500 Hz CONNECT: %zu samples active, chirp %zu, training at %zu\n", act.end - act.begin,
                        g.chirp, t0 - act.begin);
        }
    }
    for (Modulation mod : {Modulation::DBPSK, Modulation::DQPSK, Modulation::MFSK16, Modulation::MFSK16_FAST}) {
        for (int b = 0; b < 3; ++b) {
            McPair p(mod);
            std::vector<Bytes> sent;
            const int nf = std::getenv("TRUTH_MC_FRAMES") ? std::atoi(std::getenv("TRUTH_MC_FRAMES")) : 3;
            for (int i = 0; i < nf; ++i) {
                auto f = v2::DataFrame::makeData(kLocal, kPeer, static_cast<uint16_t>(500 + 3 * b + i),
                                                 Bytes(40, static_cast<uint8_t>(0x30 + i + 7 * b)));
                f.flags |= (i < nf - 1) ? v2::Flags::MORE_FRAG : (v2::Flags::FINAL | v2::Flags::PHYSICAL_BURST_END);
                sent.push_back(f.serialize());
            }
            const Air a = onAir(p.tx.transmitBurst(sent, static_cast<uint16_t>(5 + b)), -200.0f, rng);
            const McGeometry g = mcGeometry(p.tx.mcDpskConfig());
            MCDPSKWaveform wf(p.tx.mcDpskConfig());
            wf.configure(mod, CodeRate::R1_4);
            const size_t data_len = static_cast<size_t>(wf.getDataOnlySamplesForCompactFrame(kCodewords));
            const size_t t0 = locateTraining(a, g);
            const Span act = activeSpan(a.clean);
            const std::string m = modulationToString(mod);
            using SS = snr_scale::Span;
            noteLevel("MC-DPSK chirp (DATA " + m + ")", levelBelowPeakDb(a, {act.begin, act.begin + g.chirp}),
                      {SS::McDpskChirp, mod});
            noteLevel("DATA " + m + " training", levelBelowPeakDb(a, {t0, t0 + g.training}),
                      {SS::McDpskTraining, mod});
            const size_t d0 = t0 + g.training + g.reference;
            noteLevel("DATA " + m + " payload", levelBelowPeakDb(a, {d0, d0 + static_cast<size_t>(nf) * data_len}),
                      {SS::McDpskPayload, mod});
            // The RF envelope (analytic signal) peak over the audio sample peak, 10 ms of burst edges
            // excluded, broadband and through a 300-2700 Hz SSB filter (BUG-TX-RF-ENVELOPE-NOT-AUDIO-PEAK).
            auto& st = g_levels["DATA " + m + " payload"];
            st.env_db += envelopeOverSamplePeak(a.clean, act, 480).over_db;
            st.ssb_env_db += envelopeOverSamplePeak(a.clean, act, 480, true).over_db;
            ++st.n_env;
        }
    }
    std::printf("== span levels: in-band power below the transmitter's peak power A^2/2 (noise-free; %s) ==\n",
                peak_control::enabled() ? "peak control on" : "peak control off");
    for (const auto& [kind, st] : g_levels) {
        double m = 0.0, m2 = 0.0;
        for (double x : st.v) { m += x; m2 += x * x; }
        m /= st.v.size();
        const double sd = std::sqrt(std::max(0.0, m2 / st.v.size() - m * m));
        const double table = snr_scale::levelDb(st.id);
        std::printf("  %-32s %+7.2f dB (sd %.2f, %zu)", kind.c_str(), m, sd, st.v.size());
        if (std::isfinite(table)) {
            // The table holds the mean of what is measured here: within 3 sd of the run, or 0.15 dB.
            const double allow = std::max(0.15, 3.0 * sd);
            const bool ok = std::fabs(m - table) <= allow;
            if (!ok) ++failures;
            std::printf("  snr_scale %+.2f %s", table, ok ? "ok" : "FAIL");
        } else {
            std::printf("  (not a channel-SNR span)");
        }
        if (st.n_env) {
            std::printf("  RF envelope over sample peak %+.2f dB, through SSB %+.2f dB", st.env_db / st.n_env,
                        st.ssb_env_db / st.n_env);
        }
        std::printf("\n");
    }
}

// ----------------------------------------------------------------------------------------------

// Per noise level, each family's mean channel-SNR error (published - dial) and the spread across
// families: what a waveform switch moves the channel SNR by on a static channel.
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

// Mean error (published - truth) of one estimate per noise level, judged where the mean truth lies
// in [lo, hi].
// The training fit's certified top (the header: its ceiling's 1 dB point, 10.9 dB, less a margin).
constexpr double kTrainingTopDb = 10.0;

void judge(const std::string& family, const std::string& estimate, double lo, double hi, double tol) {
    std::map<double, std::vector<const Row*>> by_level;
    for (const Row& r : rows) {
        if (r.family == family && r.estimate == estimate) by_level[r.noise_db].push_back(&r);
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
        // The bias bound plus the readings' own sampling error (z standard errors, z family-wise over
        // the run's cells, truth_judge.hpp): the larger of their observed scatter and their modelled
        // one (a cell can hold one frame near a family's decode floor on a fading channel, where one
        // power-ratio reading scatters 1-2 dB).
        const double model = nm > 0 ? std::sqrt(m2 / nm) : 0.0;
        truth_judge::add(buf, std::fabs(e), tol, std::max(sd, model) / std::sqrt(n));
    }
}

}  // namespace

int main() {
    setLogLevel(std::getenv("TRUTH_VERBOSE") ? LogLevel::INFO : LogLevel::WARN);
    if (std::getenv("TRUTH_LEVELS_ONLY")) {  // the noise-free span levels alone (seconds)
        mfskScale();
        spanLevels();
        toneAckSweepToDial();
        return failures ? 1 : 0;
    }
    std::mt19937 rng(20261211);
    // Noise re the modem reference; the dial (channel SNR) about +34 .. -12 dB, the bottom at the
    // 16-FSK data-aided reading's certified floor.
    const float levels[] = {-30.0f, -20.0f, -10.0f, -4.0f, 2.0f, 8.0f, 12.0f, 16.0f};

    if (std::getenv("TRUTH_DIAG")) setvbuf(stdout, nullptr, _IOLBF, 0);  // in order with the log
    std::printf("== CONNECT (v2, DBPSK control) ==\n");
    for (float noise : levels) runConnect(noise, 3 * truthRepeat(), rng);
    if (std::getenv("TRUTH_DIAG")) return 0;  // the CONNECT section's diagnostics alone
    std::printf("== CONNECT 16-FSK (the M-FSK handshake frame, the CONNECT retry) ==\n");
    for (float noise : levels) runConnectMfsk(noise, 3 * truthRepeat(), rng);
    std::printf("== CONNECT 500 Hz (v2, DBPSK control, the narrowband handshake profile) ==\n");
    for (float noise : levels) runConnectNarrow(noise, 3 * truthRepeat(), rng);
    for (Modulation mod : {Modulation::DBPSK, Modulation::DQPSK, Modulation::MFSK16,
                           Modulation::MFSK16_FAST}) {
        std::printf("== MC-DPSK DATA %s ==\n", modulationToString(mod));
        for (float noise : levels) runMcDpskBurst(mod, noise, 2 * truthRepeat(), rng);
    }
    // On a fading channel (TRUTH_CHANNEL) only the channel SNR is judged: the span levels are the
    // transmitter's (the static run measures them), and the phase-based readings carry the channel
    // estimate's own error there, which is the decoder's to see, not a channel truth.
    const bool fading = truthChannel() != nullptr;
    if (!fading) {
        mfskScale();
        spanLevels();
        toneAckSweepToDial();
    }

    // The data-aided readings are the channel's only on a linear TX: on the production TX they carry
    // the clip, and are printed (an empty range) beside the truth.
    const bool linear_tx = !peak_control::enabled();
    std::printf("== judged (%s TX%s%s) ==\n", linear_tx ? "linear" : "production, peak-controlled",
                fading ? ", channel " : "", fading ? truthChannel() : "");
    if (!fading) {
    judge("CONNECT DBPSK", "physical", -6.0, 40.0, 1.0);
    judge("CONNECT DBPSK", "training", -6.0, kTrainingTopDb, 1.0);
    judge("CONNECT DBPSK 500Hz", "physical", -6.0, 40.0, 1.0);
    judge("CONNECT DBPSK 500Hz", "training", -6.0, kTrainingTopDb, 1.0);
    judge("CONNECT DBPSK", "data-aided", linear_tx ? -6.0 : 1.0, linear_tx ? 20.0 : 0.0, 1.0);
    judge("CONNECT 16FSK", "physical", -10.0, 40.0, 1.0);
    judge("CONNECT 16FSK", "data-aided", -12.0, 16.0, 1.0);  // constant envelope: never clipped
    for (const char* m : {"DBPSK", "DQPSK", "16FSK", "16FSK-F"}) {
        const std::string fam = std::string("MC-DPSK DATA ") + m;
        const bool fsk = std::string(m).find("FSK") != std::string::npos;
        judge(fam, "physical", -10.0, 40.0, 1.0);
        if (fsk) {
            judge(fam, "data-aided", -12.0, 16.0, 1.0);  // 16-FSK is constant envelope: never clipped
        } else {
            judge(fam, "data-aided", linear_tx ? -6.0 : 1.0, linear_tx ? 20.0 : 0.0, 1.0);
        }
        judge(fam, "training", -6.0, kTrainingTopDb, 1.0);
    }
    }
    // The one channel SNR (INV-SNR-SCALE-001): every frame type against the dial, wherever its
    // estimator rates it measured, and every waveform the same channel at each noise level.
    judge("CONNECT DBPSK", "channel", -60.0, 80.0, 1.0);
    judge("CONNECT DBPSK 500Hz", "channel", -60.0, 80.0, 1.0);
    judge("CONNECT 16FSK", "channel", -60.0, 80.0, 1.0);
    for (const char* m : {"DBPSK", "DQPSK", "16FSK", "16FSK-F"}) {
        judge(std::string("MC-DPSK DATA ") + m, "channel", -60.0, 80.0, 1.0);
    }
    truth_judge::bounds() = {g_bounds, g_bound_violations};
    truth_judge::judgeAll(check);
    channelSpread();
    std::printf("channel bounds: %d, %d violated\n", g_bounds, g_bound_violations);
    std::printf("%s (%d failures)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}

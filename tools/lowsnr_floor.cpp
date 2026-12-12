// lowsnr_floor: decode rate of one MC-DPSK-family frame through the PRODUCTION encoder/decoder
// (StreamingEncoder / StreamingDecoder, MC_DPSK mode) on a peak-limited transmitter, versus the GUI
// gate's --snr-db (noise sized from the 0.3048 in-band reference; every frame scaled to the same
// 0.5 PEAK by normalizeTxBurstForHardware, as --tx-model hardware does) with a dial offset.
// Compares the payload modulations a weak link can use, at their own code rates and lengths.
//
// Usage: lowsnr_floor [--channel awgn|good|moderate|poor] [--trials N] [--cfo HZ]
//                     [--held-cfo HZ] [--burst N] [--seed-base S]
//   --held-cfo HZ: the connected decoder holds HZ as the session's measured CFO (setKnownCFO, as
//     ModemEngine seeds it at connect) while the channel's CFO is --cfo: a link whose frequency
//     stepped after the session measured it (a clarifier touch, rig drift; INV-CFO-007). Each
//     chirp more than 1 Hz from HZ is then clamped to it (limitConnectedCFODrift).
//   --burst N: N compact DATA frames as one burst (one chirp, data-only continuations), as the
//     session sends a window; frames decoded are counted (N per trial).
//   --seed-base S: offsets every trial's channel seed (independent runs of the same case; --connect too).
// --connect: the CONNECT frames' decode rate, reading and fading index (mean+-sd and p05/p50/p95 over the
//   decoded CONNECTs); LOW_FIDX=1 also prints every reading to stderr as
//   FIDX,frame,snr,seed_base,trial,index,reading,frequency,temporal
//   (reading: the CONNECT's data-aided in-band SNR, -99 when unmeasured; frequency + temporal: the
//   index's two terms, StreamingDecoder::getLastFadingComponents, -1 when not published).
//   stderr: "# cfo_step redecodes= adopted=" summed over the run.
// LOW_IF=LO-HI: the receiving radio's IF filter (e.g. 1250-1750) in every mode.
// LOW_RXBP=1: also the in-band reference FIR on the received audio (the pre-2026-12-11 behaviour;
//   no production receiver has it).
#include "ultra/in_band.hpp"
#include "gui/modem/streaming_decoder.hpp"
#include "gui/modem/modem_engine.hpp"
#include "gui/modem/streaming_encoder.hpp"
#include "ota_channel_core/channel.hpp"
#include "ota_channel_core/models.hpp"
#include "protocol/frame_v2.hpp"
#include "psk/multi_carrier_dpsk.hpp"
#include "sync/chirp_sync.hpp"
#include "ultra/logging.hpp"
#include "ultra/tx_burst_normalization.hpp"
#include "ultra/peak_control.hpp"
#include "dsp/impulse_blanker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <cstdlib>
#include <memory>
#include <span>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

// --seed-base S (every mode, --connect included).
static uint64_t g_seed_base = 0;

using namespace ultra;
namespace v2 = ultra::protocol::v2;

namespace {

struct Case {
    const char* name;
    Modulation mod;
    CodeRate rate;
    int mfsk_tones;
    size_t payload;
};

}  // namespace

// The receiver's audio for one keyed transmission (already at the 0.5 peak): the simulated channel at
// the gate's --snr-db, an optional recorded noise bed (LOW_NOISE_WAV, the channel's own noise 60 dB
// down, as OTASim's real_hf_loop), the modem band-pass, and the impulse blanker as ModemEngine runs it
// (LOW_BLANK=0 turns it off).
// LOW_IF_CHEB=LO-HI: an analog-style SSB/IF filter - 6-pole Chebyshev type I, 1 dB passband ripple, as a
// highpass at LO and a lowpass at HI (cascaded RBJ biquads, bilinear) - whose skirts roll off gradually and
// whose passband ripples, unlike the windowed-sinc --rx-filter (LOW_IF), which is flat to its cutoffs.
static void applyChebyshevIf(std::vector<float>& x, double lo, double hi) {
    constexpr int kN = 6;
    const double eps = std::sqrt(std::pow(10.0, 0.1) - 1.0);
    const double v = std::asinh(1.0 / eps) / kN;
    struct Bq { double b0, b1, b2, a1, a2, z1 = 0, z2 = 0; };
    std::vector<Bq> bq;
    for (int k = 1; k <= kN / 2; ++k) {
        const double th = (2.0 * k - 1.0) * M_PI / (2.0 * kN);
        const double sg = std::sinh(v) * std::sin(th), om = std::cosh(v) * std::cos(th);
        const double w0n = std::sqrt(sg * sg + om * om), q = w0n / (2.0 * sg);
        for (int hp = 0; hp < 2; ++hp) {
            const double f0 = hp ? lo / w0n : hi * w0n;  // LP: pole radius scales up; HP: s -> wc/s inverts it
            const double w = 2.0 * M_PI * f0 / 48000.0, cw = std::cos(w), al = std::sin(w) / (2.0 * q);
            const double a0 = 1.0 + al;
            Bq b;
            if (hp) { b.b0 = (1 + cw) / 2; b.b1 = -(1 + cw); b.b2 = (1 + cw) / 2; }
            else    { b.b0 = (1 - cw) / 2; b.b1 = 1 - cw;    b.b2 = (1 - cw) / 2; }
            b.b0 /= a0; b.b1 /= a0; b.b2 /= a0; b.a1 = -2 * cw / a0; b.a2 = (1 - al) / a0;
            bq.push_back(b);
        }
    }
    for (auto& b : bq) {
        for (float& s : x) {  // transposed direct form II
            const double y = b.b0 * s + b.z1;
            b.z1 = b.b1 * s - b.a1 * y + b.z2;
            b.z2 = b.b2 * s - b.a2 * y;
            s = float(y);
        }
    }
}

static std::vector<float> receiveThroughChannel(std::vector<float> audio, float snr_db,
                                                ota_channel_core::ChannelType ch_type, float cfo,
                                                uint64_t seed,
                                                const std::shared_ptr<const std::vector<float>>& noise_loop,
                                                uint64_t bed_seed) {
    ota_channel_core::SimulatedChannel ch;
    ch.setTxBurstNormalizationEnabled(false);  // keyed at the 0.5 peak: keep it there
    ch.setSeed(seed);
    ch.configure(noise_loop ? snr_db + 60.0f : snr_db, ch_type);
    ch.setTxCFO(cfo);
    ch.transmitFromA(audio);
    audio = ch.receiveForB(audio.size());
    if (noise_loop) {
        ota_channel_core::RealHfLoopChannelModel bed(snr_db, noise_loop, bed_seed);
        std::vector<float> y;
        bed.process(std::span<const float>(audio), 0, y);
        audio.swap(y);
    }
    // LOW_IF=LO-HI: the receiving radio's IF filter (e.g. 1250-1750, a 500 Hz filter), signal and noise
    // alike, as the gate's --rx-filter (RxBandpassChannelModel).
    if (const char* f = std::getenv("LOW_IF_CHEB")) {
        const float lo = float(std::atof(f));
        const char* dash = std::strchr(f, '-');
        const float hi = dash ? float(std::atof(dash + 1)) : 0.0f;
        if (hi > lo && lo > 0.0f) applyChebyshevIf(audio, lo, hi);
    }
    if (const char* f = std::getenv("LOW_IF")) {
        const float lo = float(std::atof(f));
        const char* dash = std::strchr(f, '-');
        const float hi = dash ? float(std::atof(dash + 1)) : 0.0f;
        if (hi > lo && lo > 0.0f) {
            ota_channel_core::RxBandpassChannelModel ifil(
                std::make_unique<ota_channel_core::PassthroughChannelModel>(), lo, hi, 48000u);
            std::vector<float> y;
            ifil.process(std::span<const float>(audio.data(), audio.size()), 0, y);
            audio.swap(y);
        }
    }
    // No receive band filter: the production receive path has none (ModemEngine::rebuildFilters, the
    // TX only) and OTASim's receiver hears its audio unfiltered. Until 2026-12-11 this tool ran the
    // received audio through the in-band reference FIR (101 taps, 50-2950 Hz): its gain is not flat
    // over the 500-2500 Hz carriers, so it alone read as a 0.05 frequency CV on every CONNECT (and
    // 0.045 temporal on 16-FSK, whose tone hopping turns a static gain shape into time variation) -
    // the "0.09 high-SNR floor"; decode rates are unchanged (-12..-4 dB, 20 trials). LOW_RXBP=1 puts
    // it back, for comparison with older numbers.
    if (std::getenv("LOW_RXBP") && std::getenv("LOW_RXBP")[0] == '1') {
        const auto& taps = ultra::in_band::coefficients();
        std::vector<float> y(audio.size(), 0.0f);
        const size_t L = taps.size(), d = L / 2;
        for (size_t n = 0; n < audio.size(); ++n) {
            double acc = 0.0;
            for (size_t k = 0; k < L; ++k) {
                const long idx = long(n) + long(d) - long(k);
                if (idx >= 0 && idx < long(audio.size())) acc += double(taps[k]) * audio[size_t(idx)];
            }
            y[n] = float(acc);
        }
        audio.swap(y);
    }
    if (!(std::getenv("LOW_BLANK") && std::getenv("LOW_BLANK")[0] == '0')) {
        ultra::dsp::ImpulseBlanker blk;
        blk.process(audio.data(), audio.data(), audio.size());
    }
    return audio;
}

// --connect: the handshake frame (a real ConnectFrame) as DBPSK R1/4 x2 and as the M-FSK handshake
// frame, keyed by ModemEngine (its TX path: filter, control clip, chirp lift), decoded by a
// handshake-state (not connected) decoder.
static int runConnect(int trials, float cfo, ota_channel_core::ChannelType ch_type,
                      const std::vector<float>& snrs) {
    std::shared_ptr<const std::vector<float>> noise_loop;
    if (const char* w = std::getenv("LOW_NOISE_WAV")) {
        noise_loop = std::make_shared<const std::vector<float>>(
            ota_channel_core::loadRealHfLoopNoiseBedWav(w));
    }
    const Bytes ser = v2::ConnectFrame::makeConnect("ALPHA", "BRAVO", 0x0F, 0xFF).serialize();
    std::printf("CONNECT decode rate (production encoder + control clip h=6, 0.5 peak), "
                "CFO %.1f Hz, %d trials\n%-14s %6s |", cfo, trials, "frame", "air_s");
    for (float s : snrs) std::printf(" %4.0f", s);
    std::printf("\n");
    const int only_mfsk = std::getenv("LOW_MFSK") ? std::atoi(std::getenv("LOW_MFSK")) : -1;
    for (int mfsk = 0; mfsk <= 1; ++mfsk) {
        if (only_mfsk >= 0 && mfsk != only_mfsk) continue;
        auto cfg = ultra::mc_dpsk_presets::level8();
        cfg.samples_per_symbol = 1024;
        // LOW_NARROW=1: the 500 Hz handshake profile (4 carriers, the 1 s narrowband chirp, DBPSK);
        // it has no M-FSK frame (handshake_mfsk::fits), so only the DBPSK row runs.
        const bool narrow = std::getenv("LOW_NARROW") && std::getenv("LOW_NARROW")[0] == '1';
        if (narrow) {
            if (mfsk) continue;
            cfg = ultra::mc_dpsk_presets::narrowband();
            cfg.bits_per_symbol = 1;
        }
        std::vector<int> ok(snrs.size(), 0), via_mfsk(snrs.size(), 0), nfade(snrs.size(), 0);
        std::vector<double> snr_sum(snrs.size(), 0.0), fade_sum(snrs.size(), 0.0), fade_sq(snrs.size(), 0.0),
            phys_sum(snrs.size(), 0.0);
        std::vector<int> nphys(snrs.size(), 0);
        std::vector<std::vector<double>> fades(snrs.size());  // every decoded CONNECT's fading index
        const bool trace_fidx = std::getenv("LOW_FIDX") && std::getenv("LOW_FIDX")[0] == '1';
        // The production TX path, as a station keys it (BUG-TOOLS-TX-CHAIN-NO-CHIRP-LIFT): ModemEngine's
        // TX filter, control clip and MC-DPSK chirp lift. The CONNECT - the first one the 2-codeword
        // DBPSK frame, a retry the 16-FSK handshake frame. Every burst at the same 0.5 peak, as
        // OTASim's --tx-model hardware keys it.
        std::vector<float> frame;
        {
            gui::ModemEngine tx;
            tx.setLogPrefix("LOWTX");
            tx.setNarrowbandControl(narrow);
            frame = tx.transmit(ser);
            if (mfsk) frame = tx.transmit(ser);
        }
        (void)radio::normalizeTxBurstForHardware(frame, 0.5f);
        const double air = double(frame.size()) / 48000.0;
        for (size_t si = 0; si < snrs.size(); ++si) {
            for (int t = 1; t <= trials; ++t) {
                // The responder's idle decoder hears the CONNECT cold (the CONNECT opens the call).
                std::vector<float> audio(48000, 0.0f);
                audio.insert(audio.end(), frame.begin(), frame.end());
                audio.resize(audio.size() + 96000, 0.0f);
                audio = receiveThroughChannel(std::move(audio), snrs[si], ch_type, cfo,
                                              g_seed_base * 1000000ull + uint64_t(t) * 1000 + si,
                                              noise_loop, uint64_t(t) * 7919 + si + 1);
                // LOW_FCAR=1 (DBPSK CONNECT): each carrier's received power over the frame's last 3 s
                // (the payload, clear of the chirp) - the sum of the exact DFT bins within +-30 Hz of
                // the carrier - for the frequency-selectivity statistics the decoder does not expose.
                std::vector<double> fcar;
                if (!mfsk && std::getenv("LOW_FCAR") && std::getenv("LOW_FCAR")[0] == '1') {
                    const size_t n = 144000, end = 48000 + frame.size(), beg = end > n ? end - n : 0;
                    for (float fc : cfg.getCarrierFreqs()) {
                        double pw = 0.0;
                        const int k0 = int(std::ceil((fc + cfo - 30.0) * n / 48000.0)),
                                  k1 = int(std::floor((fc + cfo + 30.0) * n / 48000.0));
                        for (int k = k0; k <= k1; ++k) {  // Goertzel at bin k
                            const double w = 2.0 * M_PI * k / double(n), c = 2.0 * std::cos(w);
                            double s1 = 0.0, s2 = 0.0;
                            for (size_t i = beg; i < end; ++i) {
                                const double s0 = audio[i] + c * s1 - s2;
                                s2 = s1;
                                s1 = s0;
                            }
                            pw += s1 * s1 + s2 * s2 - c * s1 * s2;
                        }
                        fcar.push_back(pw / (double(n) * n));
                    }
                }
                double fcar_index = -1.0;
                gui::StreamingDecoder dec;
                dec.setLogPrefix("LOW");
                dec.setMode(protocol::WaveformMode::MC_DPSK, false);
                dec.setMCDPSKConfig(cfg);
                dec.setDataMode(Modulation::DBPSK, CodeRate::R1_4);
                for (size_t pos = 0; pos < audio.size(); pos += 4800) {
                    dec.feedAudio(audio.data() + pos, std::min<size_t>(4800, audio.size() - pos));
                    dec.processBuffer();
                }
                while (dec.hasFrame()) {
                    auto r = dec.getFrame();
                    if (r.success && v2::isConnectFrame(r.frame_type)) {
                        if (dec.hasLastFadingIndex()) {
                            const double f = dec.getLastFadingIndex();
                            fades[si].push_back(f);
                            fcar_index = f;
                            if (trace_fidx) {
                                float fq = -1.0f, tm = -1.0f;
                                if (!dec.getLastFadingComponents(fq, tm)) fq = tm = -1.0f;
                                std::fprintf(stderr, "FIDX,%s,%.1f,%llu,%d,%.4f,%.2f,%.4f,%.4f\n", mfsk ? "fsk" : "dbpsk",
                                             snrs[si], static_cast<unsigned long long>(g_seed_base), t, f,
                                             r.has_mcdpsk_data_aided_snr_db ? r.mcdpsk_data_aided_snr_db : -99.0f,
                                             fq, tm);
                            }
                            fade_sum[si] += f;
                            fade_sq[si] += f * f;
                            ++nfade[si];
                        }
                        ++ok[si];
                        via_mfsk[si] += r.handshake_mfsk;
                        snr_sum[si] += r.has_mcdpsk_data_aided_snr_db ? r.mcdpsk_data_aided_snr_db : -99;
                        if (r.has_physical_snr_db) { phys_sum[si] += std::pow(10.0, r.physical_snr_db / 10.0); ++nphys[si]; }
                        break;
                    }
                }
                if (!fcar.empty()) {
                    std::fprintf(stderr, "FCAR,%.1f,%llu,%d,%.4f", snrs[si], static_cast<unsigned long long>(g_seed_base),
                                 t, fcar_index);
                    for (double v : fcar) std::fprintf(stderr, ",%.6g", v);
                    std::fprintf(stderr, "\n");
                }
            }
        }
        std::printf("%-14s %6.2f |", mfsk ? "16FSK R1/2x1" : (narrow ? "500Hz DBPSKx2" : "DBPSK R1/4x2"), air);
        for (int v : ok) std::printf(" %4d", v);
        std::printf("   (mfsk-decoded:");
        for (int v : via_mfsk) std::printf(" %d", v);
        std::printf(")  reading:");
        for (size_t i = 0; i < snrs.size(); ++i) std::printf(" %.1f", ok[i] ? snr_sum[i] / ok[i] : -99.0);
        // The handshake's fading reading, mean +- sd over the decoded frames: the scatter of ONE
        // reading is what the entry classification's shrinkage must answer for.
        std::printf("  fading mean+-sd:");
        for (size_t i = 0; i < snrs.size(); ++i) {
            const double m = nfade[i] ? fade_sum[i] / nfade[i] : -1.0;
            const double v = nfade[i] > 1 ? std::max(0.0, (fade_sq[i] - nfade[i] * m * m) / (nfade[i] - 1)) : 0.0;
            std::printf(" %.2f+-%.2f", m, std::sqrt(v));
        }
        // Its tails (the entry classification is a threshold on ONE reading, so the quantiles matter,
        // not the mean): p05 / p50 / p95 of the decoded CONNECTs' readings.
        std::printf("  fading p05/p50/p95:");
        for (auto& v : fades) {
            if (v.empty()) { std::printf(" -"); continue; }
            std::sort(v.begin(), v.end());
            auto q = [&](double p) { return v[std::min(v.size() - 1, size_t(p * double(v.size() - 1) + 0.5))]; };
            std::printf(" %.3f/%.3f/%.3f", q(0.05), q(0.5), q(0.95));
        }
        std::printf("  physical(lin mean, n):");
        for (size_t i = 0; i < snrs.size(); ++i)
            std::printf(" %.1f/%d", nphys[i] ? 10.0 * std::log10(phys_sum[i] / nphys[i]) : -99.0, nphys[i]);
        std::printf("\n");
        std::fflush(stdout);
    }
    return 0;
}

namespace {
float g_held_cfo_hz = std::numeric_limits<float>::quiet_NaN();
int g_burst_frames = 1;
uint64_t g_step_redecodes = 0;
uint64_t g_steps_adopted = 0;
}  // namespace

int main(int argc, char** argv) {
    int trials = 20;
    float cfo = 7.3f;
    auto ch_type = ota_channel_core::ChannelType::AWGN;
    std::string ch_name = "awgn";
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--trials") && i + 1 < argc) trials = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--held-cfo") && i + 1 < argc) g_held_cfo_hz = float(std::atof(argv[++i]));
        else if (!std::strcmp(argv[i], "--burst") && i + 1 < argc) g_burst_frames = std::max(1, std::atoi(argv[++i]));
        else if (!std::strcmp(argv[i], "--seed-base") && i + 1 < argc) g_seed_base = std::strtoull(argv[++i], nullptr, 10);
        else if (!std::strcmp(argv[i], "--cfo") && i + 1 < argc) cfo = float(std::atof(argv[++i]));
        else if (!std::strcmp(argv[i], "--channel") && i + 1 < argc) {
            ch_name = argv[++i];
            if (ch_name == "good") ch_type = ota_channel_core::ChannelType::GOOD;
            else if (ch_name == "moderate") ch_type = ota_channel_core::ChannelType::MODERATE;
            else if (ch_name == "poor") ch_type = ota_channel_core::ChannelType::POOR;
        }
    }
    bool connect_mode = false;
    for (int i = 1; i < argc; ++i) if (!std::strcmp(argv[i], "--connect")) connect_mode = true;
    setLogLevel(std::getenv("LOW_DEBUG") ? LogLevel::DEBUG : LogLevel::ERROR);
    const char* only = std::getenv("LOW_ONLY");
    const std::vector<Case> cases = {
        {"DBPSK  R1/4", Modulation::DBPSK, CodeRate::R1_4, 0, 30},
        {"16FSK  R1/4", Modulation::MFSK16, CodeRate::R1_4, 0, 30},
        {"16FSK  R1/2", Modulation::MFSK16, CodeRate::R1_2, 0, 30},
        {"DQPSK  R1/4", Modulation::DQPSK, CodeRate::R1_4, 0, 30},
        {"16FSK-F", Modulation::MFSK16_FAST, CodeRate::R1_4, 0, 30},
    };
    // The session's compact DATA frame (one turbo codeword of 3 x 648 air bits, half for 16-FSK-F;
    // 52 payload bytes, the production MC-DPSK geometry): what a connected session sends at each
    // rung. (LOW_COMPACT used to choose it over the v2 LDPC codeword chain; since 2026-12-04 the
    // encoder refuses MC-DPSK DATA in any other form, so it is the only frame measured.)
    const bool compact = true;
    std::vector<float> snrs = {-14, -12, -10, -8, -6, -4, -2, 0};
    if (const char* e = std::getenv("LOW_SNR")) snrs = {float(std::atof(e))};
    if (const char* e = std::getenv("LOW_SNRS")) {  // comma list, e.g. LOW_SNRS=0,10,20
        snrs.clear();
        for (const char* q = e; *q;) {
            snrs.push_back(float(std::atof(q)));
            while (*q && *q != ',') ++q;
            if (*q == ',') ++q;
        }
    }
    if (connect_mode) return runConnect(trials, cfo, ch_type, snrs);
    std::printf("Frame decode rate, production encoder/decoder, peak-limited TX (0.5 peak), "
                "channel %s, CFO %.1f Hz, %d trials\n%-14s %6s |", ch_name.c_str(), cfo, trials,
                "payload", "air_s");
    for (float s : snrs) std::printf(" %4.0f", s);
    std::printf("\n");
    std::shared_ptr<const std::vector<float>> data_noise_loop;
    if (const char* w = std::getenv("LOW_NOISE_WAV")) {
        data_noise_loop = std::make_shared<const std::vector<float>>(
            ota_channel_core::loadRealHfLoopNoiseBedWav(w));
    }
    for (const auto& c : cases) {
        if (only && std::string(c.name).find(only) == std::string::npos) continue;
        auto cfg = ultra::mc_dpsk_presets::level8();
        cfg.samples_per_symbol = 1024;
        cfg.mfsk_tones = c.mfsk_tones;
        const Bytes payload(compact ? 52 : c.payload, 0x5A);
        // --burst N: frames seq 7.. 7+N-1, all but the last flagged MORE_FRAG (a window's frames).
        std::vector<Bytes> sers;
        for (int f = 0; f < g_burst_frames; ++f) {
            Bytes pl = payload;
            pl[0] = static_cast<uint8_t>(f);
            auto df = v2::DataFrame::makeData("ALPHA", "BRAVO", static_cast<uint16_t>(7 + f), pl, c.rate);
            if (f + 1 < g_burst_frames) df.flags |= v2::Flags::MORE_FRAG;
            sers.push_back(df.serialize());
        }
        const Bytes& ser = sers.front();
        std::vector<int> ok(snrs.size(), 0), nread(snrs.size(), 0);
        std::vector<double> reading(snrs.size(), 0.0);
        double air = 0;
        for (size_t si = 0; si < snrs.size(); ++si) {
            for (int t = 1; t <= trials; ++t) {
                gui::StreamingEncoder enc;
                enc.setMode(protocol::WaveformMode::MC_DPSK);
                enc.setMCDPSKConfig(cfg);
                enc.setDataMode(c.mod, c.rate);
                if (compact) {
                    enc.setFixedFrameCodewords(3);
                    enc.setMcDpskCompactFrames(true);
                }
                auto frame = g_burst_frames > 1 ? enc.encodeBurstLight(sers) : enc.encodeFrame(ser);
                air = double(frame.size()) / 48000.0;
                // ModemEngine clips MC-DPSK data bursts at h = 0 (applyPeakControl, 8x1024 tones)
                if (std::getenv("LOW_CLIP")) ultra::peak_control::apply(frame, 0.0f, 48000.0f, 250.0f, 2750.0f);
                (void)radio::normalizeTxBurstForHardware(frame, 0.5f);
                std::vector<float> audio(48000, 0.0f);
                audio.insert(audio.end(), frame.begin(), frame.end());
                // A connected receiver peeks the longest frame any rung may send (~7 s): give it
                // that much air after the frame, as a live stream would.
                audio.resize(audio.size() + (compact ? 480000 : 96000), 0.0f);
                // The channel, the bed, LOW_IF, the modem band-pass and the blanker: the CONNECT's
                // receiveThroughChannel (until 2026-12-09 this path had its own copy without LOW_IF,
                // so its DATA rows behind a filter were unfiltered).
                audio = receiveThroughChannel(std::move(audio), snrs[si], ch_type, cfo,
                                              g_seed_base * 1000000ull + uint64_t(t) * 1000 + si,
                                              data_noise_loop, uint64_t(t) * 7919 + si + 1);
                gui::StreamingDecoder dec;
                dec.setLogPrefix("LOW");
                dec.setMode(protocol::WaveformMode::MC_DPSK, std::getenv("LOW_DISCONNECTED") == nullptr);
                dec.setMCDPSKConfig(cfg);
                dec.setDataMode(c.mod, c.rate);
                if (compact) {
                    dec.setFixedFrameCodewords(3);
                    dec.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
                }
                if (std::isfinite(g_held_cfo_hz)) dec.setKnownCFO(g_held_cfo_hz);
                std::vector<bool> got_frame(sers.size(), false);
                auto drain = [&]() {
                    while (dec.hasFrame()) {
                        auto r = dec.getFrame();
                        if (!r.success) continue;
                        const auto df = v2::DataFrame::deserialize(r.frame_data);
                        if (!df) continue;
                        for (size_t f = 0; f < sers.size(); ++f) {
                            if (got_frame[f] || df->seq != static_cast<uint16_t>(7 + f) ||
                                df->payload.empty() || df->payload[0] != static_cast<uint8_t>(f)) {
                                continue;
                            }
                            got_frame[f] = true;
                            if (r.has_mcdpsk_data_aided_snr_db) { reading[si] += r.mcdpsk_data_aided_snr_db; ++nread[si]; }
                        }
                    }
                };
                for (size_t pos = 0; pos < audio.size(); pos += 4800) {
                    dec.feedAudio(audio.data() + pos, std::min<size_t>(4800, audio.size() - pos));
                    dec.processBuffer();
                    drain();
                }
                drain();
                for (bool g : got_frame) ok[si] += g ? 1 : 0;
                g_step_redecodes += dec.cfoStepRedecodesForTesting();
                g_steps_adopted += dec.cfoStepsAdoptedForTesting();
            }
        }
        std::printf("%-14s %6.2f |", c.name, air);
        for (int v : ok) std::printf(" %4d", v);
        std::fprintf(stderr, "# cfo_step redecodes=%llu adopted=%llu\n",
                     static_cast<unsigned long long>(g_step_redecodes),
                     static_cast<unsigned long long>(g_steps_adopted));
        g_step_redecodes = g_steps_adopted = 0;
        std::printf("   reading:");
        for (size_t i = 0; i < snrs.size(); ++i) std::printf(" %.1f", nread[i] ? reading[i] / nread[i] : -99.0);
        std::printf("\n");
        std::fflush(stdout);
    }
    return 0;
}

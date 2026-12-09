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
//   --seed-base S: offsets every trial's channel seed (independent runs of the same case).
//   stderr: "# cfo_step redecodes= adopted=" summed over the run.
// --fast-policy: per trial, the initiator's PONG reading and whether the FAST and the robust first
//   CONNECT decode on one channel draw (runFastPolicy; ModemEngine::fastHandshakeForFirstConnect's
//   threshold is judged on it). LOW_NARROW=1 the 500 Hz handshake; LOW_IF=LO-HI the receiving radio's
//   IF filter (e.g. 1250-1750) in every mode.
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
    {
        static const auto taps = ota_channel_core::modemBandpassFirCoefficients();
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
        // The production TX path, as a station keys it (BUG-TOOLS-TX-CHAIN-NO-CHIRP-LIFT): ModemEngine's
        // TX filter, control clip and MC-DPSK chirp lift. Its PING, then the CONNECT - the first one the
        // 2-codeword DBPSK frame, a retry the 16-FSK handshake frame. Every burst at the same 0.5 peak,
        // as OTASim's --tx-model hardware keys it.
        std::vector<float> ping_tx, frame;
        {
            gui::ModemEngine tx;
            tx.setLogPrefix("LOWTX");
            tx.setNarrowbandControl(narrow);
            ping_tx = tx.transmitPing();
            frame = tx.transmit(ser);
            if (mfsk) frame = tx.transmit(ser);
        }
        (void)sim::normalizeTxBurstForHardware(ping_tx, 0.5f);
        (void)sim::normalizeTxBurstForHardware(frame, 0.5f);
        const double air = double(frame.size()) / 48000.0;
        for (size_t si = 0; si < snrs.size(); ++si) {
            for (int t = 1; t <= trials; ++t) {
                // The responder hears the initiator's PING first (it PONGs, then expects a
                // CONNECT): a cold decoder takes a first-contact frame whose first codeword fails
                // for a PING.
                std::vector<float> audio(48000, 0.0f);
                audio.insert(audio.end(), ping_tx.begin(), ping_tx.end());
                audio.resize(audio.size() + 96000, 0.0f);
                audio.insert(audio.end(), frame.begin(), frame.end());
                audio.resize(audio.size() + 96000, 0.0f);
                audio = receiveThroughChannel(std::move(audio), snrs[si], ch_type, cfo, uint64_t(t) * 1000 + si,
                                              noise_loop, uint64_t(t) * 7919 + si + 1);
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
        std::printf("  physical(lin mean, n):");
        for (size_t i = 0; i < snrs.size(); ++i)
            std::printf(" %.1f/%d", nphys[i] ? 10.0 * std::log10(phys_sum[i] / nphys[i]) : -99.0, nphys[i]);
        std::printf("\n");
        std::fflush(stdout);
    }
    return 0;
}

// --fast-policy: the FAST first CONNECT's decision as a session takes it, per trial
// (INV-HANDSHAKE-FAST-001). The initiator keys its PING, then hears the PONG through the channel (its
// own draw and the opposite dial offset: the other direction, seconds earlier) and records the operator
// in-band reading ModemEngine::fastHandshakeForFirstConnect compares. The responder hears the PING and
// then the CONNECT on ONE channel draw, sent once as the FAST frame (one R1/2 codeword) and once as the
// robust 2-codeword frame (paired). One line per trial, the threshold judged on readings by the caller:
//   T <snr> <trial> <pong_heard> <reading_valid> <reading_db> <fast_ok> <robust_ok>
// A trial whose PONG was not heard sends no CONNECT in a session; it is printed and not decoded.
static bool decodesConnect(const std::vector<float>& audio, const MultiCarrierDPSKConfig& cfg) {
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
        if (r.success && v2::isConnectFrame(r.frame_type)) return true;
    }
    return false;
}

static int runFastPolicy(int trials, float cfo, ota_channel_core::ChannelType ch_type,
                         const std::vector<float>& snrs, uint64_t seed_base) {
    const bool narrow = std::getenv("LOW_NARROW") && std::getenv("LOW_NARROW")[0] == '1';
    auto cfg = ultra::mc_dpsk_presets::level8();
    cfg.samples_per_symbol = 1024;
    if (narrow) {
        cfg = ultra::mc_dpsk_presets::narrowband();
        cfg.bits_per_symbol = 1;
    }
    const Bytes ser = v2::ConnectFrame::makeConnect("ALPHA", "BRAVO", 0x0F, 0xFF).serialize();
    auto feed = [](gui::ModemEngine& e, const std::vector<float>& a) {
        for (size_t pos = 0; pos < a.size(); pos += 4800) {
            e.feedAudio(a.data() + pos, std::min<size_t>(4800, a.size() - pos));
            e.processRxBuffer();
        }
    };
    auto framed = [](const std::vector<float>& burst, size_t lead, size_t tail) {
        std::vector<float> a(lead, 0.0f);
        a.insert(a.end(), burst.begin(), burst.end());
        a.resize(a.size() + tail, 0.0f);
        return a;
    };
    // The keyed bursts, as ModemEngine's TX path builds them (filter, control clip, chirp lift), each at
    // the 0.5 peak: the initiator's PING, the responder's PONG, the robust CONNECT an engine with no probe
    // reading keys and the FAST one an engine that heard a clean PONG keys.
    std::vector<float> ping_tx, pong_tx, robust, fast;
    {
        gui::ModemEngine tx;
        tx.setLogPrefix("LOWTX");
        tx.setNarrowbandControl(narrow);
        ping_tx = tx.transmitPing();
        robust = tx.transmit(ser);
    }
    {
        gui::ModemEngine peer;
        peer.setLogPrefix("LOWPEER");
        peer.setNarrowbandControl(narrow);
        pong_tx = peer.transmitPong();
    }
    (void)sim::normalizeTxBurstForHardware(ping_tx, 0.5f);
    (void)sim::normalizeTxBurstForHardware(pong_tx, 0.5f);
    {
        gui::ModemEngine tx;
        tx.setLogPrefix("LOWTXF");
        tx.setNarrowbandControl(narrow);
        tx.setSynchronousMode(true);
        (void)tx.transmitPing();
        feed(tx, receiveThroughChannel(framed(pong_tx, 48000, 96000), 40.0f,
                                       ota_channel_core::ChannelType::AWGN, -cfo, 1, nullptr, 1));
        fast = tx.transmit(ser);
    }
    (void)sim::normalizeTxBurstForHardware(robust, 0.5f);
    (void)sim::normalizeTxBurstForHardware(fast, 0.5f);
    if (fast.size() >= robust.size()) {
        std::fprintf(stderr, "fast-policy: the FAST frame (%zu samples) is not shorter than the robust "
                     "one (%zu): the clean PONG did not arm it\n", fast.size(), robust.size());
        return 2;
    }
    std::printf("# fast-policy %s, CFO %.1f Hz, %d trials; air robust %.2f s, fast %.2f s\n",
                narrow ? "500 Hz" : "wideband", cfo, trials, robust.size() / 48000.0, fast.size() / 48000.0);
    for (size_t si = 0; si < snrs.size(); ++si) {
        for (int t = 1; t <= trials; ++t) {
            const uint64_t seed = seed_base + uint64_t(t) * 1000 + si;
            bool heard = false, valid = false;
            float reading = 0.0f;
            {
                gui::ModemEngine rx;
                rx.setLogPrefix("LOWPONG");
                rx.setNarrowbandControl(narrow);
                rx.setSynchronousMode(true);
                (void)rx.transmitPing();
                rx.setPingReceivedCallback([&](float) {
                    if (heard) return;
                    heard = true;
                    const auto d = gui::selectOperatorSNRDisplay(rx.getStats());
                    valid = d.valid;
                    reading = d.snr_db;
                });
                feed(rx, receiveThroughChannel(framed(pong_tx, 3 * 48000, 2 * 48000), snrs[si], ch_type,
                                               -cfo, seed + 500000, nullptr, seed + 700001));
            }
            int fast_ok = -1, robust_ok = -1;
            if (heard) {
                for (int k = 0; k < 2; ++k) {
                    std::vector<float> a = framed(ping_tx, 48000, 96000);
                    const auto& f = k ? robust : fast;
                    a.insert(a.end(), f.begin(), f.end());
                    a.resize(a.size() + 96000, 0.0f);
                    const bool ok = decodesConnect(
                        receiveThroughChannel(std::move(a), snrs[si], ch_type, cfo, seed, nullptr, seed + 1), cfg);
                    (k ? robust_ok : fast_ok) = ok ? 1 : 0;
                }
            }
            std::printf("T %.1f %d %d %d %.2f %d %d\n", snrs[si], t, heard ? 1 : 0, valid ? 1 : 0, reading,
                        fast_ok, robust_ok);
            std::fflush(stdout);
        }
    }
    return 0;
}

namespace {
float g_held_cfo_hz = std::numeric_limits<float>::quiet_NaN();
int g_burst_frames = 1;
uint64_t g_seed_base = 0;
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
    for (int i = 1; i < argc; ++i)
        if (!std::strcmp(argv[i], "--fast-policy")) return runFastPolicy(trials, cfo, ch_type, snrs, g_seed_base);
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
                (void)sim::normalizeTxBurstForHardware(frame, 0.5f);
                std::vector<float> audio(48000, 0.0f);
                audio.insert(audio.end(), frame.begin(), frame.end());
                // A connected receiver peeks the longest frame any rung may send (~7 s): give it
                // that much air after the frame, as a live stream would.
                audio.resize(audio.size() + (compact ? 480000 : 96000), 0.0f);
                ota_channel_core::SimulatedChannel ch;
                ch.setTxBurstNormalizationEnabled(false);  // keyed at the 0.5 peak: keep it there
                ch.setSeed(g_seed_base * 1000000ull + uint64_t(t) * 1000 + si);
                ch.configure(data_noise_loop ? snrs[si] + 60.0f : snrs[si], ch_type);
                ch.setTxCFO(cfo);
                ch.transmitFromA(audio);
                audio = ch.receiveForB(audio.size());
                if (data_noise_loop) {
                    ota_channel_core::RealHfLoopChannelModel bed(snrs[si], data_noise_loop,
                                                                 uint64_t(t) * 7919 + si + 1);
                    std::vector<float> y;
                    bed.process(std::span<const float>(audio), 0, y);
                    audio.swap(y);
                }
                // SimulatedChannel's noise is white over the whole 24 kHz stream; a radio's IF
                // filter (and OTASim's AWGN, which adds its noise band-limited) leaves only the
                // ~3 kHz passband. The in-band SNR is the same either way, but the chirp detector's
                // normalized correlation reads the window's TOTAL noise: without the band limit it
                // sees ~9 dB more noise than any receiver behind an SSB filter.
                {
                    static const auto taps = ota_channel_core::modemBandpassFirCoefficients();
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

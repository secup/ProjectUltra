// PingGapSpectral (INV-PING-SPECTRAL-001, BUG-PING-CLASSIFIER-CRASH): the PING verdict's noise arm reads
// the window after the chirp symbol by symbol, on its spectrum.
//
// Part 1, the statistic (ping_gap_spectral::evaluate) on synthetic spans:
//   - its false-alarm rate on noise is the design's kFalseAlarmProbability, with or without an
//     atmospheric crash in the window (crash-blind), and its verdict does not move with the receive
//     level (level-free);
//   - it sees a DBPSK and a 16-FSK payload, excises a steady interferer the frame's silence shows, and
//     a broadband payload (an OFDM anchor's) trips the level guard where a crash does not, nor a noise
//     swell under a PING whose training shows;
//   - the 500 Hz geometry has noise bins and no 16-FSK tones.
// Part 2, end to end through ModemEngine at both ends (the GUI's modem), OTASim's channel model:
//   - a PING with a crash in its window is answered (the bug: no verdict at all);
//   - a CONNECT at the 16-FSK floor (-12 dB) after a PONG is never called a PING before it has ended;
//   - an OFDM frame's anchor at 10 dB is not a PING;
//   - each at receive gains -40, 0 and +10 dB (INV-RX-LEVEL-001).
#include "gui/modem/modem_engine.hpp"
#include "gui/modem/ping_gap_spectral.hpp"
#include "ota_channel_core/models.hpp"
#include "ota_channel_core/rng.hpp"
#include "protocol/frame_v2.hpp"
#include "psk/multi_carrier_dpsk_config.hpp"
#include "ultra/logging.hpp"
#include "ultra/tx_burst_normalization.hpp"

#include <cmath>
#include <cstdio>
#include <random>
#include <span>
#include <string>
#include <vector>

using namespace ultra;
namespace pgs = ultra::gui::ping_gap_spectral;
namespace occ = ultra::ota_channel_core;
namespace v2 = ultra::protocol::v2;

namespace {

int g_run = 0, g_failed = 0;
#define CHECK(cond, ...)                         \
    do {                                         \
        ++g_run;                                 \
        if (!(cond)) {                           \
            ++g_failed;                          \
            std::printf("FAIL: " __VA_ARGS__);   \
            std::printf("\n");                   \
        }                                        \
    } while (0)

constexpr double kFs = 48000.0;

struct Spans {
    std::vector<float> training, gap, silence_a, silence_b;
};

// Training (9 symbols on the DPSK carriers), the 5000-sample window, two 80 ms silent spans; white
// noise of unit variance everywhere. train_gamma: the training's per-carrier SNR in one symbol's bin.
Spans noiseSpans(const pgs::Plan& p, std::mt19937& rng, double train_gamma) {
    std::normal_distribution<double> n01(0.0, 1.0);
    std::uniform_real_distribution<double> ph(0.0, 2.0 * M_PI);
    Spans s;
    const size_t sps = static_cast<size_t>(p.sps);
    s.training.resize(9 * sps);
    s.gap.resize(5000);
    s.silence_a.resize(3840);
    s.silence_b.resize(3840);
    for (auto* v : {&s.training, &s.gap, &s.silence_a, &s.silence_b}) {
        for (float& x : *v) x = static_cast<float>(n01(rng));
    }
    // A carrier of amplitude A puts A^2/4 into its bin; noise of variance 1 puts 1/n.
    const double amp = std::sqrt(4.0 * train_gamma / static_cast<double>(sps));
    for (size_t k = 0; k < 9; ++k) {
        for (double f : p.carriers) {
            const double phi = ph(rng);
            for (size_t i = 0; i < sps; ++i) {
                s.training[k * sps + i] +=
                    static_cast<float>(amp * std::cos(2.0 * M_PI * f * static_cast<double>(i) / kFs + phi));
            }
        }
    }
    return s;
}

pgs::Verdict judge(const pgs::Plan& p, const Spans& s, double cfo = 0.0) {
    std::vector<std::pair<const float*, size_t>> silence = {{s.silence_a.data(), s.silence_a.size()},
                                                            {s.silence_b.data(), s.silence_b.size()}};
    return pgs::evaluate(p, cfo, s.training.data(), s.training.size(), s.gap.data(), s.gap.size(),
                         silence, 3.0);
}

// An atmospheric crash: [start, start + len) of the span multiplied up (a burst of noise power).
void crash(std::vector<float>& v, size_t start, size_t len, double gain) {
    for (size_t i = start; i < std::min(v.size(), start + len); ++i) v[i] *= static_cast<float>(gain);
}

void addTone(std::vector<float>& v, size_t start, size_t len, double f, double amp, double phase) {
    for (size_t i = 0; i < len && start + i < v.size(); ++i) {
        v[start + i] += static_cast<float>(amp * std::cos(2.0 * M_PI * f * static_cast<double>(i) / kFs + phase));
    }
}

MultiCarrierDPSKConfig wideProfile() { return mc_dpsk_presets::robust_mid(); }

void testNullAndCrashes() {
    const auto p = pgs::planFor(wideProfile());
    std::mt19937 rng(20261205);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    const int trials = 4000;
    int fa_plain = 0, fa_crash = 0, broadband_crash = 0, informative_noise = 0;
    for (int t = 0; t < trials; ++t) {
        auto s = noiseSpans(p, rng, 0.0);
        auto v = judge(p, s);
        fa_plain += v.concentrated ? 1 : 0;
        informative_noise += v.informative ? 1 : 0;
        // A crash 5-60 ms long, 15-30 dB over the noise, anywhere in the window.
        const size_t len = static_cast<size_t>((0.005 + 0.055 * u(rng)) * kFs);
        const size_t start = static_cast<size_t>(u(rng) * static_cast<double>(s.gap.size() - 240));
        crash(s.gap, start, len, std::pow(10.0, (15.0 + 15.0 * u(rng)) / 20.0));
        v = judge(p, s);
        fa_crash += v.concentrated ? 1 : 0;
        broadband_crash += v.broadband_excess ? 1 : 0;
    }
    std::printf("noise: concentrated %d/%d, with a crash %d/%d (alpha %.0e), broadband guard on crash %d/%d,"
                " informative on noise %d/%d\n",
                fa_plain, trials, fa_crash, trials, pgs::kFalseAlarmProbability, broadband_crash, trials,
                informative_noise, trials);
    // alpha = 1e-3: 4 expected in 4000; under 12 holds with probability ~0.9998 for a true rate of 1e-3.
    CHECK(fa_plain <= 12, "false alarms on noise %d/%d exceed the design rate", fa_plain, trials);
    CHECK(fa_crash <= 12, "a crash in the window reads as a payload %d/%d times", fa_crash, trials);
    CHECK(informative_noise == 0, "a noise-only training called informative %d times", informative_noise);
    // A crash up to 60 ms leaves most of the 104 ms window's 5 ms sub-slots at the floor.
    CHECK(broadband_crash <= 12, "the broadband guard read a crash as a payload %d/%d", broadband_crash,
          trials);
}

void testLevelFree() {
    const auto p = pgs::planFor(wideProfile());
    std::mt19937 rng(7);
    for (int t = 0; t < 20; ++t) {
        auto s = noiseSpans(p, rng, 2.0);
        crash(s.gap, 1200, 900, 20.0);
        const auto ref = judge(p, s);
        for (double g : {std::ldexp(1.0, -14), std::ldexp(1.0, 9)}) {  // -84 dB, +54 dB, exact in float
            Spans q = s;
            for (auto* v : {&q.training, &q.gap, &q.silence_a, &q.silence_b}) {
                for (float& x : *v) x = static_cast<float>(x * g);
            }
            const auto v = judge(p, q);
            CHECK(v.gap_is_noise == ref.gap_is_noise && v.informative == ref.informative &&
                      std::abs(v.dpsk_x - ref.dpsk_x) < 1e-9 * (1.0 + ref.dpsk_x) &&
                      std::abs(v.level_ratio - ref.level_ratio) < 1e-9,
                  "the verdict moved with the receive level (gain %.3g)", g);
        }
    }
}

void testPayloadsSeen() {
    const auto p = pgs::planFor(wideProfile());
    std::mt19937 rng(11);
    std::uniform_int_distribution<int> bit(0, 1), tone(0, 15);
    const size_t sps = static_cast<size_t>(p.sps);
    const int trials = 200;
    // DBPSK: every carrier, a random phase flip per symbol, per-carrier SNR 3 dB in its bin (a
    // DBPSK CONNECT around 0 dB in-band on the peak-limited TX: its payload rides ~5.4 dB under the
    // burst's peak, 1/8 of it per carrier, 2 B T = 62 for one 21.3 ms symbol over 2900 Hz).
    int dbpsk_seen = 0, fsk_seen = 0, fsk_floor_seen = 0;
    for (int t = 0; t < trials; ++t) {
        auto s = noiseSpans(p, rng, 1.0);
        const double amp = std::sqrt(4.0 * std::pow(10.0, 0.3) / static_cast<double>(sps));
        for (double f : p.carriers) {
            for (size_t k = 0; k * sps < s.gap.size(); ++k) {
                addTone(s.gap, k * sps, sps, f, amp * (bit(rng) ? 1.0 : -1.0), 0.3);
            }
        }
        dbpsk_seen += judge(p, s).gap_is_noise ? 0 : 1;
    }
    // 16-FSK: one tone per symbol at the burst's peak, Es/N0 ~ 19 dB + the in-band SNR: 13 dB per
    // symbol (-6 dB in-band) and 6 dB (the -12 dB floor, where four symbols cannot show it: the full
    // frame is decoded first, INV-HALF-DUPLEX-REPLY-001).
    for (double gamma_db : {13.0, 6.0}) {
        int seen = 0;
        for (int t = 0; t < trials; ++t) {
            auto s = noiseSpans(p, rng, 1.0);
            const double amp = std::sqrt(4.0 * std::pow(10.0, gamma_db / 10.0) / static_cast<double>(sps));
            for (size_t k = 0; k * sps < s.gap.size(); ++k) {
                addTone(s.gap, k * sps, sps, p.tones[static_cast<size_t>(tone(rng))], amp, 0.0);
            }
            seen += judge(p, s).concentrated ? 1 : 0;
        }
        (gamma_db > 8.0 ? fsk_seen : fsk_floor_seen) = seen;
    }
    std::printf("payloads seen: DBPSK at 3 dB per carrier %d/%d, 16-FSK at 13 dB %d/%d, at 6 dB %d/%d\n",
                dbpsk_seen, trials, fsk_seen, trials, fsk_floor_seen, trials);
    CHECK(dbpsk_seen >= trials * 99 / 100, "a DBPSK payload at 3 dB per carrier read as noise");
    CHECK(fsk_seen >= trials * 98 / 100, "a 16-FSK payload at 13 dB per symbol read as noise");
}

void testInterfererExcised() {
    const auto p = pgs::planFor(wideProfile());
    std::mt19937 rng(13);
    const size_t sps = static_cast<size_t>(p.sps);
    const int trials = 400;
    int fa = 0, excised = 0;
    // A steady CW signal 15 dB over the noise in its bin, on a DPSK carrier that is also near a tone,
    // in every span of the frame (it was there before the chirp and stays).
    const double f_cw = p.carriers[3] + 2.0;
    const double amp = std::sqrt(4.0 * std::pow(10.0, 1.5) / static_cast<double>(sps));
    for (int t = 0; t < trials; ++t) {
        auto s = noiseSpans(p, rng, 0.0);
        addTone(s.gap, 0, s.gap.size(), f_cw, amp, 0.1);
        addTone(s.silence_a, 0, s.silence_a.size(), f_cw, amp, 0.7);
        addTone(s.silence_b, 0, s.silence_b.size(), f_cw, amp, 1.9);
        addTone(s.training, 0, s.training.size(), f_cw, amp, 2.3);
        const auto v = judge(p, s);
        fa += v.gap_is_noise ? 0 : 1;
        excised += v.excised >= 1 ? 1 : 0;
    }
    std::printf("steady CW on a carrier: excised %d/%d, PING read as a frame %d/%d\n", excised, trials,
                fa, trials);
    CHECK(excised == trials, "the frame's silence did not excise a steady interferer (%d/%d)", excised,
          trials);
    CHECK(fa <= 4, "a steady interferer made a PING read as a frame %d/%d times", fa, trials);
}

void testBroadbandPayload() {
    const auto p = pgs::planFor(wideProfile());
    std::mt19937 rng(17);
    std::normal_distribution<double> n01(0.0, 1.0);
    const int trials = 200;
    int seen6 = 0, seen3 = 0, concentrated = 0;
    for (int t = 0; t < trials; ++t) {
        // Spread over the band like an OFDM payload: white power filling the frame after the chirp
        // (training span and window), 6 and 3 dB over the noise. The frame's quietest 5 ms sits at
        // ~0.4 of its mean, so the guard trips from ~+4 dB on stationary noise.
        for (double db : {6.0, 3.0}) {
            auto s = noiseSpans(p, rng, 0.0);
            const double sd = std::sqrt(std::pow(10.0, db / 10.0));
            for (float& x : s.training) x += static_cast<float>(sd * n01(rng));
            for (float& x : s.gap) x += static_cast<float>(sd * n01(rng));
            const auto v = judge(p, s);
            (db > 4.0 ? seen6 : seen3) += v.gap_is_noise ? 0 : 1;
            concentrated += v.concentrated ? 1 : 0;
        }
    }
    std::printf("broadband payload: seen at +6 dB %d/%d, at +3 dB %d/%d (concentration test %d/%d: "
                "blind to it, as designed)\n", seen6, trials, seen3, trials, concentrated, 2 * trials);
    CHECK(seen6 >= trials * 99 / 100, "a broadband payload at +6 dB read as noise");
}

// Atmospheric noise swells and ebbs over tenths of a second: the frame after the chirp can sit in a
// swell its silent spans missed. A PING whose training shows on its carriers is an MC-DPSK frame and
// the broadband guard leaves it alone; one whose training does not show is judged by the guard, and a
// swell over the whole training span and window reads as a broadband payload (the residual).
void testSwellAndTrainingVisibility() {
    const auto p = pgs::planFor(wideProfile());
    std::mt19937 rng(23);
    const int trials = 200;
    int visible_noise = 0, invisible_noise = 0;
    for (int t = 0; t < trials; ++t) {
        for (double gamma : {4.0, 0.0}) {  // training 6 dB per carrier per symbol, or none
            auto s = noiseSpans(p, rng, gamma);
            // The noise 6 dB up from the training on: the silent spans heard the ebb.
            for (float& x : s.training) x *= 2.0f;
            for (float& x : s.gap) x *= 2.0f;
            const auto v = judge(p, s);
            (gamma > 0.0 ? visible_noise : invisible_noise) += v.gap_is_noise ? 1 : 0;
            if (gamma > 0.0 && !v.training_visible) {
                CHECK(false, "a training 6 dB per carrier per symbol did not show");
            }
        }
    }
    std::printf("noise 6 dB up from the training on: PING read as noise %d/%d with its training "
                "visible, %d/%d without\n", visible_noise, trials, invisible_noise, trials);
    CHECK(visible_noise >= trials * 99 / 100,
          "a swell made a PING with a visible training read as a frame (%d/%d)", visible_noise, trials);
}

void testNarrowbandPlan() {
    const auto p = pgs::planFor(mc_dpsk_presets::narrowband());
    CHECK(p.valid(), "the 500 Hz geometry has a plan");
    CHECK(p.carriers.size() == 4 && p.noise.size() == 6 && p.tones.empty(),
          "500 Hz: 4 carriers, 2 whole bins between each pair, no 16-FSK (got %zu/%zu/%zu)",
          p.carriers.size(), p.noise.size(), p.tones.size());
    const auto w = pgs::planFor(wideProfile());
    CHECK(w.carriers.size() == 8 && w.noise.size() == 35 && w.tones.size() == 16,
          "wideband: 8 carriers, 5 whole bins between each pair, 16 tones (got %zu/%zu/%zu)",
          w.carriers.size(), w.noise.size(), w.tones.size());
    std::mt19937 rng(19);
    int fa = 0;
    for (int t = 0; t < 2000; ++t) {
        auto s = noiseSpans(p, rng, 0.0);
        fa += judge(p, s).concentrated ? 1 : 0;
    }
    std::printf("500 Hz noise: concentrated %d/2000\n", fa);
    CHECK(fa <= 8, "500 Hz false alarms %d/2000", fa);
}

// ── Part 2: ModemEngine at both ends ─────────────────────────────────────────────────────────────

std::vector<float> peakLimited(std::vector<float> s) {
    (void)sim::normalizeTxBurstForHardware(s, sim::kHardwareTxDefaultPeakTarget);
    return s;
}

struct Heard {
    int pings = 0, early_pings = 0, frames = 0;
};

// [1.5 s][loud PING + 1.5 s if after_pong][frame][4.5 s] through AWGN at snr_db, the dial 7.3 Hz off,
// the receiving station's audio gain; a crash (crash_db over the noise) at crash_at_s into the frame.
Heard listen(const std::vector<float>& frame, const std::vector<float>& loud_ping, bool after_pong,
             float snr_db, float rx_gain_db, uint64_t seed, double crash_at_s = -1.0,
             double crash_len_s = 0.0, double crash_db = 0.0) {
    std::vector<float> audio(72000, 0.0f);
    if (after_pong) {
        for (float v : loud_ping) audio.push_back(v * 10.0f);
        audio.resize(audio.size() + 72000, 0.0f);
    }
    const size_t frame_start = audio.size();
    audio.insert(audio.end(), frame.begin(), frame.end());
    const size_t frame_end = audio.size();
    audio.resize(audio.size() + 216000, 0.0f);

    occ::ChannelConfig cfg;
    cfg.type = occ::ChannelType::AWGN;
    cfg.snr_db = snr_db;
    cfg.cfo_hz = 7.3f;
    auto ch = occ::createChannelModel(cfg, occ::RngRoot(seed), "rx");
    std::vector<float> y;
    ch->process(std::span<const float>(audio), 0, y);
    if (crash_at_s >= 0.0) {
        // The crash: a burst of noise crash_db over the channel's noise (a gated copy of it, scaled).
        std::mt19937 rng(static_cast<uint32_t>(seed));
        std::normal_distribution<double> n01(0.0, 1.0);
        const double sigma = occ::modemReferenceNoiseStddev(snr_db) * std::pow(10.0, crash_db / 20.0);
        const size_t c0 = frame_start + static_cast<size_t>(crash_at_s * kFs);
        for (size_t i = c0; i < std::min(y.size(), c0 + static_cast<size_t>(crash_len_s * kFs)); ++i) {
            y[i] += static_cast<float>(sigma * n01(rng));
        }
    }
    const float g = std::pow(10.0f, rx_gain_db / 20.0f);
    for (float& v : y) v = std::clamp(v * g, -1.0f, 1.0f);  // a sound card clips at full scale

    gui::ModemEngine rx;
    rx.setSynchronousMode(true);
    Heard h;
    size_t fed = 0;
    rx.setPingObserver([&](float, float) {
        if (fed <= frame_start) return;
        ++h.pings;
        if (fed < frame_end) ++h.early_pings;
    });
    rx.setRawDataCallback([&](const Bytes&) {
        if (fed > frame_start) ++h.frames;
    });
    for (size_t i = 0; i < y.size(); i += 960) {
        const size_t n = std::min<size_t>(960, y.size() - i);
        rx.feedAudio(y.data() + i, n);
        fed += n;
        rx.processRxBuffer();
    }
    return h;
}

// Where the PING's audio ends (its reference symbol's last sample): its window starts there.
double pingAudioEndS(const std::vector<float>& ping) {
    size_t last = 0;
    for (size_t i = 0; i < ping.size(); ++i) {
        if (std::abs(ping[i]) > 1e-4f) last = i;
    }
    return static_cast<double>(last) / kFs;
}

void testEndToEnd() {
    gui::ModemEngine tx;
    tx.setLogPrefix("TX");
    const auto ping = peakLimited(tx.transmitPing());
    const Bytes connect = v2::ConnectFrame::makeConnect("ALPHA", "BRAVO", 0xFF, 0x00).serialize();
    const auto connect_dbpsk = peakLimited(tx.transmit(connect));
    const auto connect_fsk = peakLimited(tx.transmit(connect));  // every retry is 16-FSK
    gui::ModemEngine otx;
    otx.setLogPrefix("OFDM");
    otx.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
    const std::string text(40, 'x');
    const auto ofdm = peakLimited(otx.transmit(
        v2::makeFixedDataFrame("ALPHA", "BRAVO", 1, Bytes(text.begin(), text.end()), CodeRate::R1_2,
                               otx.getFixedFrameCodewords())
            .serialize()));
    const double window_s = pingAudioEndS(ping);

    for (float gain : {-40.0f, 0.0f, 10.0f}) {
        // The bug: a crash 25 dB over the noise, 40 ms, inside the window after the PING's reference
        // symbol (the ~104 ms the verdict reads) - first contact, no PONG yet.
        int answered = 0, runs = 0;
        for (float snr : {0.0f, 3.0f, 6.0f}) {
            for (uint64_t seed = 1; seed <= 2; ++seed) {
                const auto h = listen(ping, ping, false, snr, gain, seed * 101 + static_cast<uint64_t>(snr + 20),
                                      window_s + 0.03, 0.04, 25.0);
                answered += h.pings > 0 ? 1 : 0;
                ++runs;
            }
        }
        std::printf("rx gain %+.0f dB: PING with a crash in its window answered %d/%d\n", gain, answered,
                    runs);
        CHECK(answered == runs, "rx gain %+.0f dB: a PING with a crash in its window went unanswered "
              "(%d/%d)", gain, answered, runs);

        // A CONNECT at the 16-FSK floor after a PONG: never a PING before the frame has ended.
        int early = 0, fsk_pings = 0, decoded = 0;
        for (uint64_t seed = 1; seed <= 3; ++seed) {
            const auto a = listen(connect_dbpsk, ping, true, -12.0f, gain, 500 + seed);
            const auto b = listen(connect_fsk, ping, true, -12.0f, gain, 600 + seed);
            early += a.early_pings + b.early_pings;
            fsk_pings += b.pings;
            decoded += a.frames + b.frames;
        }
        std::printf("rx gain %+.0f dB: CONNECT at -12 dB after a PONG: early PINGs %d, 16-FSK PINGs %d, "
                    "decoded %d\n", gain, early, fsk_pings, decoded);
        CHECK(early == 0, "rx gain %+.0f dB: a CONNECT at the floor was called a PING while on the air",
              gain);
        CHECK(fsk_pings == 0, "rx gain %+.0f dB: a 16-FSK CONNECT was called a PING", gain);

        // An OFDM frame's anchor at 10 dB, heard by an idle station: not a PING.
        int ofdm_pings = 0;
        for (uint64_t seed = 1; seed <= 2; ++seed) {
            ofdm_pings += listen(ofdm, ping, false, 10.0f, gain, 700 + seed).pings;
        }
        CHECK(ofdm_pings == 0, "rx gain %+.0f dB: an OFDM frame at 10 dB was called a PING", gain);
    }
}

}  // namespace

int main() {
    ultra::setLogLevel(ultra::LogLevel::ERROR);
    testNullAndCrashes();
    testLevelFree();
    testPayloadsSeen();
    testInterfererExcised();
    testBroadbandPayload();
    testSwellAndTrainingVisibility();
    testNarrowbandPlan();
    testEndToEnd();
    std::printf("PingGapSpectral: %d/%d passed\n", g_run - g_failed, g_run);
    return g_failed == 0 ? 0 : 1;
}

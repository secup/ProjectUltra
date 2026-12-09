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
//   - the 500 Hz geometry has noise bins and no 16-FSK tones;
//   - first contact (BUG-PING-FIRST-CONTACT-NOISE-QUANTILE): the DPSK test's threshold rises to what a
//     payload at the frame's own level clears; noise windows over the bare 1e-3 quantile under a
//     strong training read as noise there, and payloads at the training's level and at the margin
//     under it are still seen;
//   - the OFDM anchor test (BUG-PING-OFDM-ANCHOR): the wideband plan carries the OFDM_CHIRP grid (the
//     500 Hz one none: its OFDM anchor sweeps 500 ms, the MC-DPSK chirp 1000 ms), its LTS-pair
//     statistic holds its false-alarm share on noise and under a crash, a PING's own training never
//     runs it (it shows) at the timing and CFO errors a lock makes, and an anchor at 0 dB in a noise
//     ebb that hides it from the broadband guard is seen.
//   - a receive filter narrower than the chirp (BUG-PING-SSB-FILTER-TRAINING-UNSEEN, 300-2100 Hz):
//     with the receiver's learned noise floor the bins outside it are left out, noise holds the
//     design's false-alarm rates (the LTS-pair test read 20 % of filtered noise windows as an anchor
//     over every carrier), and a PING's training shows as it does unfiltered.
// Part 2, end to end through ModemEngine at both ends (the GUI's modem), OTASim's channel model:
//   - a PING with a crash in its window is answered (the bug: no verdict at all);
//   - a CONNECT at the 16-FSK floor (-12 dB) after a PONG is never called a PING before it has ended;
//   - an OFDM frame's anchor at 6 and 10 dB is not a PING;
//   - a 500 Hz station's PING heard by a default-bandwidth station (no IF filter) is answered;
//   - a PING through a 1.8 kHz IF filter at -6 dB is answered;
//   - each at receive gains -40, 0 and +10 dB (INV-RX-LEVEL-001).
#include "audio/spectral_carrier_sense.hpp"
#include "gui/modem/modem_engine.hpp"
#include "gui/modem/ping_gap_spectral.hpp"
#include "ota_channel_core/models.hpp"
#include "ota_channel_core/rng.hpp"
#include "protocol/frame_v2.hpp"
#include "psk/multi_carrier_dpsk.hpp"
#include "psk/multi_carrier_dpsk_config.hpp"
#include "ultra/dsp.hpp"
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
    int ofdm_plain = 0, ofdm_crash = 0, payload_plain = 0;
    double z_sum = 0.0;
    for (int t = 0; t < trials; ++t) {
        auto s = noiseSpans(p, rng, 0.0);
        auto v = judge(p, s);
        fa_plain += v.concentrated ? 1 : 0;
        ofdm_plain += v.ofdm_anchor ? 1 : 0;
        payload_plain += (v.concentrated || v.ofdm_anchor) ? 1 : 0;
        z_sum += v.ofdm_z;
        informative_noise += v.informative ? 1 : 0;
        {
            // A crash over the LTS windows of the training span (the anchor test reads [48, 2192)).
            auto c = s;
            const size_t len = static_cast<size_t>((0.005 + 0.040 * u(rng)) * kFs);
            const size_t start = static_cast<size_t>(u(rng) * 2000.0);
            crash(c.training, start, len, std::pow(10.0, (15.0 + 15.0 * u(rng)) / 20.0));
            ofdm_crash += judge(p, c).ofdm_anchor ? 1 : 0;
        }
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
    // The LTS-pair test's share (alpha / 3 here: DPSK, 16-FSK, OFDM): 1.3 expected in 4000 at most
    // (e^-z bounds its tail); 6 or more has probability ~0.002 at that rate. Z ~ Exp(1): mean 1.
    std::printf("noise: OFDM anchor %d/%d, with a crash over the LTS %d/%d, mean Z %.2f; any payload "
                "test %d/%d\n", ofdm_plain, trials, ofdm_crash, trials, z_sum / trials, payload_plain,
                trials);
    CHECK(ofdm_plain <= 6, "noise read as an OFDM anchor %d/%d times", ofdm_plain, trials);
    CHECK(ofdm_crash <= 6, "a crash read as an OFDM anchor %d/%d times", ofdm_crash, trials);
    CHECK(std::fabs(z_sum / trials - 1.0) < 0.1, "the LTS-pair statistic's mean on noise is %.3f, not 1",
          z_sum / trials);
    CHECK(payload_plain <= 12, "the payload tests together called noise a frame %d/%d times",
          payload_plain, trials);
}

// The OFDM anchor test: the plans; a PING's own training never runs it (its training shows) at the
// timing and CFO errors a real lock makes; an OFDM anchor in an ebbing noise bed - the broadband
// guard blind to it - is seen.
void testOfdmAnchorPlan() {
    const auto w = pgs::planFor(wideProfile());
    const ModemConfig g = presets::balanced();
    CHECK(w.ofdmAnchor() && w.ofdm_fft == g.fft_size && w.ofdm_symbol == g.getSymbolDuration() &&
              w.ofdm_carriers.size() == g.num_carriers,
          "wideband: the OFDM_CHIRP grid (%zu/%zu/%zu)", w.ofdm_fft, w.ofdm_symbol,
          w.ofdm_carriers.size());
    CHECK(!pgs::planFor(mc_dpsk_presets::narrowband()).ofdmAnchor(),
          "500 Hz: no OFDM anchor shares the 1000 ms MC-DPSK chirp");

    // A PING at 40 dB: its 8 tones restart each symbol and the pair windows straddle symbols, so
    // the training alone lines up phasors in the bins around its carriers.
    ultra::MultiCarrierDPSKModulator mod(wideProfile());
    auto pre = mod.generatePreamble();
    const auto chirp = wideProfile().getChirpConfig();
    const size_t ts =
        static_cast<size_t>(kFs * (2.0 * chirp.duration_ms + 2.0 * chirp.gap_ms) / 1000.0);
    double train_power = 0.0;
    for (size_t i = ts; i < pre.size(); ++i) train_power += static_cast<double>(pre[i]) * pre[i];
    train_power /= static_cast<double>(pre.size() - ts);
    pre.resize(pre.size() + 30000, 0.0f);
    std::mt19937 rng(41);
    std::normal_distribution<double> n01(0.0, std::sqrt(train_power) * 0.01);
    for (float& x : pre) x += static_cast<float>(n01(rng));
    const size_t sps = static_cast<size_t>(w.sps);
    double z_max = 0.0;
    int runs = 0, anchors = 0, invisible = 0;
    for (int off = -48; off <= 48; off += 8) {
        for (double cfo : {-2.4, 0.0, 2.4}) {  // the chirp CFO's multipath phantom on ITU Moderate
            const size_t a = static_cast<size_t>(static_cast<long>(ts) + off);
            // The two silent gaps, 10 ms guards trimmed: [up][gap][down][gap].
            const size_t chirp_len = static_cast<size_t>(kFs * chirp.duration_ms / 1000.0);
            const size_t gap_len = static_cast<size_t>(kFs * chirp.gap_ms / 1000.0);
            std::vector<std::pair<const float*, size_t>> silence = {
                {pre.data() + chirp_len + 480, gap_len - 960},
                {pre.data() + 2 * chirp_len + gap_len + 480, gap_len - 960}};
            const auto v = pgs::evaluate(w, cfo, pre.data() + a, 9 * sps, pre.data() + a + 9 * sps,
                                         5000, silence, 3.0);
            z_max = std::max(z_max, v.ofdm_z);
            anchors += v.ofdm_anchor ? 1 : 0;
            invisible += v.training_visible ? 0 : 1;
            ++runs;
        }
    }
    std::printf("PING at 40 dB, lock timing +-48, CFO error +-2.4 Hz: OFDM anchor %d/%d, training "
                "not visible %d/%d (ungated LTS-pair Z at most %.2f)\n", anchors, runs, invisible, runs,
                z_max);
    CHECK(anchors == 0 && invisible == 0, "a PING's training ran or tripped the OFDM anchor test");

    // An OFDM_CHIRP anchor (the frame a third party's session sends) after the lock, 0 dB average
    // in-band over the noise of its training span, in a bed that ebbed 3 dB from the silent spans
    // to the frame: the broadband guard cannot see it (its quietest 5 ms sits under the silence's
    // median); the LTS pair can.
    gui::ModemEngine otx;
    otx.setLogPrefix("OFDM");
    otx.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
    const std::string text(40, 'x');
    const auto ofdm = otx.transmit(
        v2::makeFixedDataFrame("ALPHA", "BRAVO", 1, Bytes(text.begin(), text.end()), CodeRate::R1_2,
                               otx.getFixedFrameCodewords())
            .serialize());
    size_t first = 0;
    while (first < ofdm.size() && ofdm[first] == 0.0f) ++first;
    const size_t ots = first + ts;  // [up][gap][down][gap], the same chirp
    double ofdm_power = 0.0;
    for (size_t i = ots; i < ots + 9 * sps + 5000; ++i) ofdm_power += static_cast<double>(ofdm[i]) * ofdm[i];
    ofdm_power /= static_cast<double>(9 * sps + 5000);
    // White noise whose in-band (50-2950 Hz) share equals the frame's power: sigma^2 2900 / 24000.
    const double sigma = std::sqrt(ofdm_power * 24000.0 / 2900.0);
    std::normal_distribution<double> nn(0.0, 1.0);
    const int trials = 200;
    int seen = 0, guard_seen = 0, judged_noise = 0;
    for (int t = 0; t < trials; ++t) {
        Spans sp;
        sp.training.resize(9 * sps);
        sp.gap.resize(5000);
        sp.silence_a.resize(3840);
        sp.silence_b.resize(3840);
        for (size_t i = 0; i < sp.training.size(); ++i) {
            sp.training[i] = static_cast<float>(ofdm[ots + i] + sigma * nn(rng));
        }
        for (size_t i = 0; i < sp.gap.size(); ++i) {
            sp.gap[i] = static_cast<float>(ofdm[ots + 9 * sps + i] + sigma * nn(rng));
        }
        for (auto* v : {&sp.silence_a, &sp.silence_b}) {
            for (float& x : *v) x = static_cast<float>(std::sqrt(2.0) * sigma * nn(rng));
        }
        const auto v = judge(w, sp, 0.0);
        seen += v.ofdm_anchor ? 1 : 0;
        guard_seen += v.broadband_excess ? 1 : 0;
        judged_noise += v.gap_is_noise ? 1 : 0;
    }
    std::printf("OFDM anchor at 0 dB in a 3 dB ebb: LTS pair seen %d/%d, broadband guard %d/%d, read "
                "as noise %d/%d\n", seen, trials, guard_seen, trials, judged_noise, trials);
    CHECK(seen >= trials * 97 / 100, "an OFDM anchor at 0 dB read as no LTS pair (%d/%d)", seen, trials);
    CHECK(judged_noise <= trials * 3 / 100, "an OFDM anchor at 0 dB read as noise (%d/%d)", judged_noise,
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

// First contact (BUG-PING-FIRST-CONTACT-NOISE-QUANTILE). A default-bandwidth station called by a 500 Hz
// station judged the window of a strong PING (training ~25 per symbol at the margin) on four symbols
// of noise that happened to clear the bare 1e-3 quantile (X 26.6-27.0 against 26.1, reproducible on
// one OTASim seed) and lost a PING cycle. At first contact the payload hypothesis is a payload at the
// frame's own level: the threshold is what such a payload clears.
void testFirstContact() {
    for (const bool narrow : {true, false}) {
        const auto p = pgs::planFor(narrow ? mc_dpsk_presets::narrowband() : wideProfile());
        const size_t sps = static_cast<size_t>(p.sps);
        std::mt19937 rng(narrow ? 31 : 37);
        std::uniform_int_distribution<int> bit(0, 1);
        // (a) Noise windows under a training 15 dB per carrier per symbol (a PING heard well: the
        // TNC case read ~17 dB per carrier in its training symbols).
        const int trials = 20000;
        int over_bare = 0, over_bare_noise_first = 0, first_contact_fa = 0;
        double fc_sum = 0.0, thr = 0.0;
        for (int t = 0; t < trials; ++t) {
            const auto s = noiseSpans(p, rng, std::pow(10.0, 1.5));
            const auto v = judge(p, s);
            thr = v.threshold;
            fc_sum += v.first_contact_threshold;
            const bool dpsk_over = v.dpsk_x > v.threshold;
            over_bare += dpsk_over ? 1 : 0;
            if (dpsk_over && v.gap_is_noise_first_contact) ++over_bare_noise_first;
            first_contact_fa += v.gap_is_noise_first_contact ? 0 : 1;
        }
        std::printf("%s, training 15 dB: DPSK over the bare quantile (%.1f) %d/%d; of those, noise at first "
                    "contact %d (mean first-contact threshold %.1f); first-contact false alarms %d/%d\n",
                    narrow ? "500 Hz" : "wideband", thr, over_bare, trials, over_bare_noise_first,
                    fc_sum / trials, first_contact_fa, trials);
        CHECK(over_bare >= 5, "too few noise windows over the bare quantile to test (%d)", over_bare);
        CHECK(over_bare_noise_first >= over_bare * 9 / 10,
              "noise over the bare quantile still a payload at first contact (%d of %d)",
              over_bare_noise_first, over_bare);
        CHECK(first_contact_fa <= over_bare, "first contact raised the false-alarm rate");
        // (b) A DBPSK payload in the window at the training's level and 3 dB under it (the margin),
        // under a training of 15 and 9 dB: the first-contact test must still see it (the bound's
        // design: misses <= 1e-3 at the margin level).
        for (const double train_db : {15.0, 9.0}) {
        for (const double down_db : {0.0, 3.0}) {
            int seen = 0, seen_bare = 0;
            const int n_pay = 400;
            for (int t = 0; t < n_pay; ++t) {
                auto s = noiseSpans(p, rng, std::pow(10.0, train_db / 10.0));
                const double gamma = std::pow(10.0, (train_db - down_db) / 10.0);
                const double amp = std::sqrt(4.0 * gamma / static_cast<double>(sps));
                for (double f : p.carriers) {
                    for (size_t k = 0; k * sps < s.gap.size(); ++k) {
                        addTone(s.gap, k * sps, sps, f, amp * (bit(rng) ? 1.0 : -1.0), 0.3);
                    }
                }
                const auto v = judge(p, s);
                seen += v.gap_is_noise_first_contact ? 0 : 1;
                seen_bare += v.gap_is_noise ? 0 : 1;
            }
            std::printf("%s: a DBPSK payload %.0f dB under a %.0f dB training seen at first contact "
                        "%d/%d (bare test %d)\n", narrow ? "500 Hz" : "wideband", down_db, train_db, seen,
                        n_pay, seen_bare);
            // The raised threshold may lose a payload at the margin with probability <= 1e-3 on top of
            // the bare test's own misses (a 500 Hz window of 4 symbols at 6 dB per carrier: ~2 %).
            CHECK(seen >= seen_bare - 2, "first contact lost a payload %.0f dB under its %.0f dB "
                  "training the bare test saw (%d against %d of %d)", down_db, train_db, seen,
                  seen_bare, n_pay);
            CHECK(down_db > 0.0 || seen == n_pay, "a payload at its training's level read as noise at "
                  "first contact (%d/%d)", seen, n_pay);
        }
        }
    }
}

// ── Part 2: ModemEngine at both ends ─────────────────────────────────────────────────────────────

std::vector<float> peakLimited(std::vector<float> s) {
    (void)sim::normalizeTxBurstForHardware(s, sim::kHardwareTxDefaultPeakTarget);
    return s;
}

// A receive filter (an ideal one: every bin outside [lo, hi] removed), over the whole record.
std::vector<float> brickWall(const std::vector<float>& x, double lo, double hi) {
    size_t n = 1;
    while (n < x.size()) n <<= 1;
    FFT fft(n);
    std::vector<Complex> a(n, Complex(0.0f, 0.0f)), b(n);
    for (size_t i = 0; i < x.size(); ++i) a[i] = Complex(x[i], 0.0f);
    fft.forward(a, b);
    for (size_t k = 0; k < n; ++k) {
        const double f = static_cast<double>(k <= n / 2 ? k : n - k) * kFs / static_cast<double>(n);
        if (f < lo || f > hi) b[k] = Complex(0.0f, 0.0f);
    }
    fft.inverse(b, a);
    std::vector<float> y(x.size());
    for (size_t i = 0; i < x.size(); ++i) y[i] = a[i].real();
    return y;
}

// What the receiver's carrier sense learns from 5.5 s of white noise through [lo, hi] (no filter: lo 0).
std::shared_ptr<const audio::NoiseFloorShape> learnedFloor(std::mt19937& rng, double lo, double hi) {
    std::normal_distribution<double> n01(0.0, 1.0);
    std::vector<float> x(262144);
    for (float& v : x) v = static_cast<float>(n01(rng));
    if (lo > 0.0) x = brickWall(x, lo, hi);
    audio::SpectralCarrierSense cs;
    cs.observe(x.data(), x.size());
    return cs.noiseFloorShape();
}

// Spans as noiseSpans, cut from ONE record through the receive filter (the filter runs on the stream).
Spans filteredSpans(const pgs::Plan& p, std::mt19937& rng, double train_gamma, double lo, double hi) {
    const Spans raw = noiseSpans(p, rng, train_gamma);
    std::vector<float> rec;
    for (const auto* v : {&raw.silence_a, &raw.silence_b, &raw.training, &raw.gap}) {
        rec.insert(rec.end(), v->begin(), v->end());
    }
    rec = brickWall(rec, lo, hi);
    Spans s;
    size_t at = 0;
    for (auto [dst, len] : {std::pair{&s.silence_a, raw.silence_a.size()}, std::pair{&s.silence_b, raw.silence_b.size()},
                            std::pair{&s.training, raw.training.size()}, std::pair{&s.gap, raw.gap.size()}}) {
        dst->assign(rec.begin() + static_cast<std::ptrdiff_t>(at), rec.begin() + static_cast<std::ptrdiff_t>(at + len));
        at += len;
    }
    return s;
}

pgs::Verdict judgeWith(const pgs::Plan& p, const Spans& s, const audio::NoiseFloorShape* floor) {
    std::vector<std::pair<const float*, size_t>> silence = {{s.silence_a.data(), s.silence_a.size()},
                                                            {s.silence_b.data(), s.silence_b.size()}};
    return pgs::evaluate(p, 0.0, s.training.data(), s.training.size(), s.gap.data(), s.gap.size(),
                         silence, 3.0, floor);
}

void testReceiveFilter() {
    const auto p = pgs::planFor(wideProfile());
    std::mt19937 rng(20261209);
    constexpr double kLo = 300.0, kHi = 2100.0;
    const auto floor = learnedFloor(rng, kLo, kHi);
    const auto flat = learnedFloor(rng, 0.0, 0.0);
    CHECK(floor && flat, "the carrier sense published no floor after 5.5 s");
    if (!floor || !flat) return;

    // Which bins keep noise of their own: the carriers inside the filter, by their main lobes.
    const auto bc = pgs::binNoiseFor(floor.get(), p.carriers, 0.0, p.sps, kFs);
    int in_band = 0, wrong = 0;
    const double lobe = kFs / p.sps;
    for (size_t c = 0; c < p.carriers.size(); ++c) {
        const double f = p.carriers[c];
        if (f > kLo + lobe && f < kHi - lobe) {
            ++in_band;
            wrong += bc.passed[c] ? 0 : 1;
        }
        if (f < kLo - lobe || f > kHi + lobe) wrong += bc.passed[c] ? 1 : 0;
    }
    std::printf("300-2100 Hz filter: carriers kept %d/%zu (%d inside), misjudged %d\n",
                static_cast<int>(p.carriers.size()) - bc.unpassed, p.carriers.size(), in_band, wrong);
    CHECK(wrong == 0, "%d carriers judged on the wrong side of the filter", wrong);
    // No filter: every bin keeps its noise, read on one scale (the floor's own estimation spread).
    const auto bf = pgs::binNoiseFor(flat.get(), p.noise, 0.0, p.sps, kFs);
    double lo_s = 1e300, hi_s = 0.0;
    for (double sc : bf.scale) lo_s = std::min(lo_s, sc), hi_s = std::max(hi_s, sc);
    std::printf("no filter: noise bins kept %zu/%zu, scale spread %.2f\n", p.noise.size() - bf.unpassed,
                p.noise.size(), hi_s / lo_s);
    CHECK(bf.unpassed == 0, "no filter: %d noise bins left out", bf.unpassed);
    CHECK(hi_s / lo_s < 1.6, "no filter: the bins' scales spread %.2fx", hi_s / lo_s);

    // Noise alone through the filter: the design's false-alarm rates with the floor; without it the
    // LTS-pair test reads the filtered-out carriers' leakage as a pair.
    const int trials = 1000;
    int conc = 0, anchor = 0, informative = 0, visible = 0, anchor_raw = 0;
    for (int t = 0; t < trials; ++t) {
        const Spans s = filteredSpans(p, rng, 0.0, kLo, kHi);
        const auto v = judgeWith(p, s, floor.get());
        conc += v.concentrated ? 1 : 0;
        anchor += v.ofdm_anchor ? 1 : 0;
        informative += v.informative ? 1 : 0;
        visible += v.training_visible ? 1 : 0;
        anchor_raw += judgeWith(p, s, nullptr).ofdm_anchor ? 1 : 0;
    }
    std::printf("filtered noise: concentrated %d/%d, OFDM anchor %d/%d (without the floor %d/%d), "
                "training visible %d/%d, informative %d/%d\n", conc, trials, anchor, trials, anchor_raw,
                trials, visible, trials, informative, trials);
    // alpha 1e-3 (shared by up to three tests): 1 expected in 1000; 6 or more has probability < 1e-3.
    CHECK(conc <= 5, "filtered noise read as a payload %d/%d", conc, trials);
    CHECK(anchor <= 5, "filtered noise read as an OFDM anchor %d/%d", anchor, trials);
    CHECK(visible <= 5, "filtered noise read as a visible training %d/%d", visible, trials);
    CHECK(informative == 0, "a filtered noise training called informative %d times", informative);

    // A PING's training through the filter at a per-carrier SNR of 0 dB per symbol: read as an
    // MC-DPSK training, its silent window as noise, as often as without the filter.
    int vis_open = 0, vis_filt = 0, vis_raw = 0, quiet_open = 0, quiet_filt = 0, quiet_raw = 0;
    const int ptrials = 300;
    for (int t = 0; t < ptrials; ++t) {
        const Spans o = noiseSpans(p, rng, 1.0);
        const auto vo = judgeWith(p, o, flat.get());
        vis_open += vo.training_visible ? 1 : 0;
        quiet_open += vo.gap_is_noise ? 1 : 0;
        const Spans f = filteredSpans(p, rng, 1.0, kLo, kHi);
        const auto vf = judgeWith(p, f, floor.get());
        vis_filt += vf.training_visible ? 1 : 0;
        quiet_filt += vf.gap_is_noise ? 1 : 0;
        const auto vr = judgeWith(p, f, nullptr);
        vis_raw += vr.training_visible ? 1 : 0;
        quiet_raw += vr.gap_is_noise ? 1 : 0;
    }
    std::printf("PING training at 0 dB per carrier: visible %d/%d open, %d/%d filtered (without the "
                "floor %d/%d); window read as noise %d / %d (%d)\n", vis_open, ptrials, vis_filt, ptrials,
                vis_raw, ptrials, quiet_open, quiet_filt, quiet_raw);
    CHECK(vis_filt >= vis_open * 9 / 10, "through the filter the training showed %d/%d (open %d)", vis_filt,
          ptrials, vis_open);
    CHECK(quiet_filt >= quiet_open * 97 / 100, "through the filter the PING's window read as noise %d/%d "
          "(open %d)", quiet_filt, ptrials, quiet_open);
}

struct Heard {
    int pings = 0, early_pings = 0, frames = 0;
};

// [1.5 s][loud PING + 1.5 s if after_pong][frame][4.5 s] through AWGN at snr_db, the dial 7.3 Hz off,
// the receiving station's audio gain; a crash (crash_db over the noise) at crash_at_s into the frame.
Heard listen(const std::vector<float>& frame, const std::vector<float>& loud_ping, bool after_pong,
             float snr_db, float rx_gain_db, uint64_t seed, double crash_at_s = -1.0,
             double crash_len_s = 0.0, double crash_db = 0.0, float rx_lo_hz = 0.0f,
             float rx_hi_hz = 0.0f) {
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
    cfg.rx_filter_low_hz = rx_lo_hz;  // the receiving radio's IF filter (0: none)
    cfg.rx_filter_high_hz = rx_hi_hz;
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
    gui::ModemEngine ntx;
    ntx.setLogPrefix("NB");
    ntx.setNarrowbandControl(true);
    const auto nb_ping = peakLimited(ntx.transmitPing());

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

        // An OFDM frame's anchor heard by an idle station: not a PING (BUG-PING-OFDM-ANCHOR; the
        // statistic's reach under a noise ebb is testOfdmAnchorPlan's).
        int ofdm_pings = 0, ofdm_runs = 0;
        for (float snr : {6.0f, 10.0f}) {
            for (uint64_t seed = 1; seed <= 2; ++seed) {
                ofdm_pings += listen(ofdm, ping, false, snr, gain,
                                     700 + seed + static_cast<uint64_t>(snr) * 10).pings > 0 ? 1 : 0;
                ++ofdm_runs;
            }
        }
        // A 500 Hz station's PING heard by a default-bandwidth station (no IF filter), first contact.
        int nb_answered = 0, nb_runs = 0;
        for (float snr : {6.0f, 10.0f, 15.0f}) {
            for (uint64_t seed = 1; seed <= 2; ++seed) {
                nb_answered += listen(nb_ping, nb_ping, false, snr, gain,
                                      800 + seed + static_cast<uint64_t>(snr) * 10).pings > 0 ? 1 : 0;
                ++nb_runs;
            }
        }
        std::printf("rx gain %+.0f dB: 500 Hz PING heard wideband answered %d/%d\n", gain, nb_answered,
                    nb_runs);
        // A PING through a 1.8 kHz IF filter (300-2100 Hz) at -6 dB, first contact
        // (BUG-PING-SSB-FILTER-TRAINING-UNSEEN: 18 of 20 answered before, 20 of 20 open).
        int filt_answered = 0, filt_runs = 0;
        for (uint64_t seed = 1; seed <= 4; ++seed) {
            filt_answered += listen(ping, ping, false, -6.0f, gain, 900 + seed, -1.0, 0.0, 0.0, 300.0f,
                                    2100.0f).pings > 0 ? 1 : 0;
            ++filt_runs;
        }
        std::printf("rx gain %+.0f dB: PING through a 300-2100 Hz filter at -6 dB answered %d/%d\n", gain,
                    filt_answered, filt_runs);
        CHECK(filt_answered == filt_runs, "rx gain %+.0f dB: a PING through a 1.8 kHz filter went "
              "unanswered (%d/%d)", gain, filt_answered, filt_runs);
        CHECK(nb_answered == nb_runs, "rx gain %+.0f dB: a 500 Hz PING heard wideband went unanswered "
              "(%d/%d)", gain, nb_answered, nb_runs);

        std::printf("rx gain %+.0f dB: OFDM anchor at 6/10 dB called a PING %d/%d\n", gain, ofdm_pings,
                    ofdm_runs);
        CHECK(ofdm_pings == 0, "rx gain %+.0f dB: an OFDM frame was called a PING (%d/%d)", gain,
              ofdm_pings, ofdm_runs);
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
    testOfdmAnchorPlan();
    testFirstContact();
    testReceiveFilter();
    testEndToEnd();
    std::printf("PingGapSpectral: %d/%d passed\n", g_run - g_failed, g_run);
    return g_failed == 0 ? 0 : 1;
}

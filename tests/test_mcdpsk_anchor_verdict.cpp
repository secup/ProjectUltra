// McDpskAnchorVerdict (BUG-MCDPSK-16FSK-READ-AS-OFDM-ANCHOR, BUG-LISTENER-LOCKS-OFDM-CHIRP): a
// connected MC-DPSK decoder drops a lock whose training span starts with an OFDM anchor's LTS pair
// (StreamingDecoder::connectedLockIsOfdmAnchor, ping_gap_spectral's LTS-pair test). The test judges
// only a frame that does not visibly carry the MC-DPSK family; until 2026-12-10 "visibly" meant its
// DPSK training alone, and a 16-FSK first frame whose training did not show (its payload plainly
// did: mfsk_x 67.8 over 28.9) was dropped as an anchor and cost the sender an RTO resend.
//
// Both halves on real encoder audio (the StreamingEncoder ModemEngine runs), peak-limited as a radio
// keys it (radio::normalizeTxBurstForHardware); the verdict as connectedLockIsOfdmAnchor reads it, the
// lock's timing error over +-48 samples and its CFO error over +-1 Hz, the channel's bulk delay taken
// out as a chirp lock does:
//   1. 16-FSK and 16-FSK-F compact first frames, AWGN and ITU Good, -12 to +20 dB: no frame whose
//      16-FSK payload shows reads as an anchor; the rest (nothing shows: the noise hypothesis's) at no
//      more than the LTS-pair test's false-alarm share. Plus one frame per cell through a connected
//      decoder end to end: none dropped.
//   2. wideband OFDM_CHIRP anchors, AWGN, Good and Moderate, -3 to +30 dB: the 16-FSK statistic reads
//      an OFDM window visible at its null rate only (its max-over-sum is scale-free), so the verdict
//      differs from the training-only gate on at most those windows; every anchor from 20 dB is seen.
//   3. 500 Hz: no anchor test (its plan carries no OFDM anchor).
// Test-only sizing: ULTRA_ANCHOR_VERDICT_FRAMES=N frames per sweep cell (default 50; the proof ran
// 1000), ULTRA_ANCHOR_VERDICT_SKIP_DECODE=1 skips the end-to-end decodes.
#include "gui/modem/ping_gap_spectral.hpp"
#include "gui/modem/streaming_decoder.hpp"
#include "gui/modem/streaming_encoder.hpp"
#include "ota_channel_core/models.hpp"
#include "ota_channel_core/rng.hpp"
#include "protocol/frame_v2.hpp"
#include "psk/multi_carrier_dpsk_config.hpp"
#include "ultra/logging.hpp"
#include "ultra/tx_burst_normalization.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <span>
#include <string>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;
namespace occ = ultra::ota_channel_core;

namespace {

int g_run = 0, g_failed = 0;
#define CHECK(cond, ...)                       \
    do {                                       \
        ++g_run;                               \
        if (!(cond)) {                         \
            ++g_failed;                        \
            std::printf("FAIL: " __VA_ARGS__); \
            std::printf("\n");                 \
        }                                      \
    } while (0)

constexpr float kDialHz = 7.3f;
constexpr size_t kFs = 48000;

// Frames per cell of the verdict sweeps (ULTRA_ANCHOR_VERDICT_FRAMES, default 50; the proof ran 1000).
int framesPerCell() {
    if (const char* e = std::getenv("ULTRA_ANCHOR_VERDICT_FRAMES")) {
        const int n = std::atoi(e);
        if (n > 0) return n;
    }
    return 50;
}

std::vector<float> peakLimited(std::vector<float> s) {
    (void)radio::normalizeTxBurstForHardware(s, radio::kHardwareTxDefaultPeakTarget);
    return s;
}

std::vector<float> throughChannel(const std::vector<float>& air, occ::ChannelType type, float snr_db,
                                  uint64_t seed, float cfo_hz = kDialHz) {
    occ::ChannelConfig cfg;
    cfg.type = type;
    cfg.snr_db = snr_db;
    cfg.cfo_hz = cfo_hz;
    cfg.seed = seed;
    auto ch = occ::createChannelModel(cfg, occ::RngRoot(seed), "rx");
    std::vector<float> y;
    ch->process(std::span<const float>(air), 0, y);
    return y;
}

struct Counts {
    uint32_t dropped = 0;
    int decoded = 0;
};

// The connected MC-DPSK decoder at the session rung `rx_mod`, fed in 100 ms chunks.
Counts listen(const std::vector<float>& rx, Modulation rx_mod) {
    StreamingDecoder decoder;
    decoder.setLogPrefix("RX");
    decoder.setKnownCFO(kDialHz);
    decoder.setMode(protocol::WaveformMode::MC_DPSK, /*connected=*/true);
    decoder.setMCDPSKConfig(mc_dpsk_presets::robust());
    decoder.setDataMode(rx_mod, CodeRate::R1_4);
    decoder.setFixedFrameCodewords(3);
    decoder.setMcDpskSessionAddresses(v2::hashCallsign("BRAVO"), v2::hashCallsign("ALPHA"));
    decoder.setRealTimeAudio(true);
    Counts c;
    constexpr size_t kChunk = 4800;
    for (size_t pos = 0; pos < rx.size(); pos += kChunk) {
        decoder.feedAudio(rx.data() + pos, std::min(kChunk, rx.size() - pos));
        decoder.processBuffer();
        while (decoder.hasFrame()) {
            const auto r = decoder.getFrame();
            if (r.success && v2::isDataFrame(r.frame_type)) ++c.decoded;
        }
    }
    c.dropped = decoder.ofdmAnchorLocksDroppedForTesting();
    return c;
}

// Part 1: compact 16-FSK / 16-FSK-F first frames, one per key-down, 3 s of silence between.
void testMfskFirstFramesAreNotAnchors() {
    const int n = 1;  // ~2 s of decoding per frame
    uint32_t total_dropped = 0;
    int total_frames = 0;
    for (Modulation mod : {Modulation::MFSK16, Modulation::MFSK16_FAST}) {
        StreamingEncoder enc;
        enc.setMode(protocol::WaveformMode::MC_DPSK);
        enc.setMCDPSKConfig(mc_dpsk_presets::robust());
        enc.setDataMode(mod, CodeRate::R1_4);
        enc.setFixedFrameCodewords(3);
        enc.setMcDpskCompactFrames(true);
        std::vector<float> air(2 * kFs, 0.0f);
        for (int b = 0; b < n; ++b) {
            auto frame = v2::DataFrame::makeData("ALPHA", "BRAVO", static_cast<uint16_t>(100 + b),
                                                 Bytes(40, static_cast<uint8_t>(0x30 + b)), CodeRate::R1_4);
            frame.flags = static_cast<uint8_t>(v2::Flags::VERSION_V2 | v2::Flags::MORE_FRAG);
            const auto burst = peakLimited(enc.encodeBurstLight({frame.serialize()}));
            air.insert(air.end(), burst.begin(), burst.end());
            air.resize(air.size() + 3 * kFs, 0.0f);
        }
        air.resize(air.size() + 8 * kFs, 0.0f);
        for (occ::ChannelType ch : {occ::ChannelType::AWGN, occ::ChannelType::GOOD}) {
            for (float snr : {-12.0f, -9.0f, -6.0f, -3.0f, 0.0f, 5.0f, 10.0f, 20.0f}) {
                const uint64_t seed = 1000u + static_cast<uint64_t>(snr + 50.0f) * 7u +
                                      (ch == occ::ChannelType::GOOD ? 3u : 0u) +
                                      (mod == Modulation::MFSK16 ? 0u : 11u);
                const Counts c = listen(throughChannel(air, ch, snr, seed), mod);
                std::printf("%s %s %5.1f dB: %d/%d decoded, %u dropped as an OFDM anchor\n",
                            modulationToString(mod), ch == occ::ChannelType::AWGN ? "AWGN" : "Good",
                            snr, c.decoded, n, c.dropped);
                std::fflush(stdout);
                total_dropped += c.dropped;
                total_frames += n;
            }
        }
    }
    std::printf("16-FSK first frames: %u of %d dropped as OFDM anchors\n", total_dropped, total_frames);
    CHECK(total_dropped == 0, "%u 16-FSK first frame(s) dropped as OFDM anchors", total_dropped);
}


// The verdict itself (ping_gap_spectral::evaluate, as connectedLockIsOfdmAnchor reads it) on many
// frames: each burst's spans cut at its own training start, the lock's timing error uniform over
// +-48 samples and its CFO error over +-1 Hz. Returns the frames read as an OFDM anchor.
struct SweepCounts {
    int frames = 0, anchors = 0, invisible = 0, mfsk_visible = 0, anchors_mfsk_visible = 0;
    // The verdict before BUG-MCDPSK-16FSK-READ-AS-OFDM-ANCHOR's fix: the LTS-pair test gated on the
    // DPSK training alone.
    int anchors_training_gate = 0;
    double z_max_invisible = 0.0;
};

namespace pgs = ultra::gui::ping_gap_spectral;

SweepCounts judgeBursts(const std::vector<float>& rx, const std::vector<size_t>& training_starts,
                        const MultiCarrierDPSKConfig& profile, uint32_t seed) {
    const auto plan = pgs::planFor(profile);
    const auto chirp = profile.getChirpConfig();
    const size_t chirp_len = static_cast<size_t>(kFs * chirp.duration_ms / 1000.0);
    const size_t gap_len = static_cast<size_t>(kFs * chirp.gap_ms / 1000.0);
    const size_t guard = static_cast<size_t>(kFs * pgs::kSilenceGuardMs / 1000.0);
    const size_t sps = static_cast<size_t>(profile.samples_per_symbol);
    const size_t train = 9 * sps;
    const size_t window = std::max<size_t>(5000, 3 * sps);
    std::mt19937 rng(seed);
    std::uniform_int_distribution<int> jitter(-48, 48);
    std::uniform_real_distribution<double> cfo_err(-1.0, 1.0);
    SweepCounts c;
    for (size_t ts0 : training_starts) {
        const size_t ts = static_cast<size_t>(static_cast<long>(ts0) + jitter(rng));
        if (ts + train + window > rx.size()) continue;
        std::vector<std::pair<const float*, size_t>> silence = {
            {rx.data() + ts - gap_len + guard, gap_len - 2 * guard},
            {rx.data() + ts - 2 * gap_len - chirp_len + guard, gap_len - 2 * guard}};
        const auto v = pgs::evaluate(plan, cfo_err(rng), rx.data() + ts, train,
                                     rx.data() + ts + train, window, silence, 3.0);
        if (!v.valid) continue;
        ++c.frames;
        c.anchors += v.ofdm_anchor ? 1 : 0;
        c.anchors_training_gate += (!v.training_visible && v.ofdm_z > v.ofdm_threshold) ? 1 : 0;
        c.invisible += v.training_visible ? 0 : 1;
        const bool mfsk_visible = v.mfsk_x > v.threshold;
        c.mfsk_visible += mfsk_visible ? 1 : 0;
        c.anchors_mfsk_visible += (v.ofdm_anchor && mfsk_visible) ? 1 : 0;
        if (!v.training_visible) c.z_max_invisible = std::max(c.z_max_invisible, v.ofdm_z);
    }
    return c;
}

// The channel model's bulk delay (its Hilbert filter's group delay; the fading paths around it): the
// lag of the strongest input/output cross-correlation at high SNR. A receiver's chirp lock absorbs it;
// the spans judged here are shifted by it.
size_t channelDelay(occ::ChannelType ch, const std::vector<float>& air) {
    const size_t n = std::min<size_t>(air.size(), 3 * kFs);
    const std::vector<float> x(air.begin(), air.begin() + static_cast<long>(n));
    const auto y = throughChannel(x, ch, 60.0f, 77u, 0.0f);
    size_t best = 0;
    double best_c = -1.0;
    for (size_t lag = 0; lag < 6000 && lag < n; ++lag) {
        double c = 0.0;
        for (size_t i = 0; i + lag < y.size() && i < n; i += 4) c += static_cast<double>(x[i]) * y[i + lag];
        if (std::abs(c) > best_c) { best_c = std::abs(c); best = lag; }
    }
    return best;
}

std::vector<size_t> shifted(const std::vector<size_t>& starts, size_t d) {
    std::vector<size_t> out;
    for (size_t s : starts) out.push_back(s + d);
    return out;
}

const char* channelName(occ::ChannelType ch) {
    switch (ch) {
        case occ::ChannelType::AWGN: return "AWGN";
        case occ::ChannelType::GOOD: return "Good";
        case occ::ChannelType::MODERATE: return "Moderate";
        default: return "?";
    }
}

// Part 1b: the same frames, the verdict alone, many of them.
void testMfskVerdictSweep() {
    const int n = framesPerCell();
    int total = 0, anchors = 0, anchors_visible = 0;
    for (Modulation mod : {Modulation::MFSK16, Modulation::MFSK16_FAST}) {
        StreamingEncoder enc;
        enc.setMode(protocol::WaveformMode::MC_DPSK);
        enc.setMCDPSKConfig(mc_dpsk_presets::robust());
        enc.setDataMode(mod, CodeRate::R1_4);
        enc.setFixedFrameCodewords(3);
        enc.setMcDpskCompactFrames(true);
        auto frame = v2::DataFrame::makeData("ALPHA", "BRAVO", 100, Bytes(40, 0x30), CodeRate::R1_4);
        frame.flags = static_cast<uint8_t>(v2::Flags::VERSION_V2 | v2::Flags::MORE_FRAG);
        const auto burst = peakLimited(enc.encodeBurstLight({frame.serialize()}));
        size_t first = 0;
        while (first < burst.size() && burst[first] == 0.0f) ++first;
        MultiCarrierDPSKConfig profile = mc_dpsk_presets::robust();
        profile.mfsk_tones = 16;
        const auto chirp = profile.getChirpConfig();
        const size_t lead = static_cast<size_t>(kFs * (2.0 * chirp.duration_ms + 2.0 * chirp.gap_ms) / 1000.0);
        // Only the preamble and the window matter: [burst up to the window's end][1 s silence].
        const size_t keep = std::min(burst.size(), first + lead + 9 * 1024 + 6000);
        std::vector<float> air(kFs, 0.0f);
        std::vector<size_t> starts;
        for (int b = 0; b < n; ++b) {
            starts.push_back(air.size() + first + lead);
            air.insert(air.end(), burst.begin(), burst.begin() + static_cast<long>(keep));
            air.resize(air.size() + kFs, 0.0f);
        }
        const size_t delays[2] = {channelDelay(occ::ChannelType::AWGN, air),
                                  channelDelay(occ::ChannelType::GOOD, air)};
        std::printf("channel delay: AWGN %zu, Good %zu samples\n", delays[0], delays[1]);
        for (occ::ChannelType ch : {occ::ChannelType::AWGN, occ::ChannelType::GOOD}) {
            for (float snr : {-12.0f, -9.0f, -6.0f, -3.0f, 0.0f, 5.0f, 10.0f, 20.0f}) {
                const uint64_t seed = 5000u + static_cast<uint64_t>(snr + 50.0f) * 7u +
                                      (ch == occ::ChannelType::GOOD ? 3u : 0u) +
                                      (mod == Modulation::MFSK16 ? 0u : 11u);
                const auto rx = throughChannel(air, ch, snr, seed, 0.0f);  // the dial: the lock CFO error only
                const auto c = judgeBursts(rx, shifted(starts, delays[ch == occ::ChannelType::GOOD ? 1 : 0]),
                                           profile, static_cast<uint32_t>(seed));
                std::printf("verdict %s %s %5.1f dB: %d frames, OFDM anchor %d (%d with the 16-FSK payload "
                            "visible), training not visible %d (LTS-pair Z there up to %.1f), 16-FSK visible %d\n",
                            modulationToString(mod), channelName(ch), snr, c.frames, c.anchors,
                            c.anchors_mfsk_visible, c.invisible, c.z_max_invisible, c.mfsk_visible);
                std::fflush(stdout);
                total += c.frames;
                anchors += c.anchors;
                anchors_visible += c.anchors_mfsk_visible;
            }
        }
    }
    // A frame where neither the training nor the payload shows reads as noise to every test, and the
    // LTS-pair test calls noise an anchor at its false-alarm share (kFalseAlarmProbability split over
    // the three tests): such a frame is the noise hypothesis's, by design. The bound: that share's
    // expected count plus four of its standard deviations plus three.
    const double share = pgs::kFalseAlarmProbability / 3.0;
    const double expect = share * static_cast<double>(total);
    const int bound = static_cast<int>(expect + 4.0 * std::sqrt(expect) + 3.0);
    std::printf("16-FSK frames, the verdict alone: %d of %d read as OFDM anchors, %d of them with the "
                "16-FSK payload visible (noise share: %.1f expected, bound %d)\n",
                anchors, total, anchors_visible, expect, bound);
    CHECK(anchors_visible == 0, "%d 16-FSK frames whose payload showed read as OFDM anchors", anchors_visible);
    CHECK(anchors <= bound, "%d of %d 16-FSK frames read as OFDM anchors (bound %d)", anchors, total, bound);
}

// Part 2: wideband OFDM_CHIRP anchors (a control frame with the full chirp anchor, as a dual-listen
// listener hears every OFDM anchor of its session) must still read as anchors, and the 16-FSK
// statistic must never call their window an MC-DPSK frame's: its slot statistic, the loudest of the
// 16 tone bins over their sum, is scale-free, and an OFDM symbol fills those bins with ~iid complex
// Gaussian cells (59 carriers of random data, the symbol boundaries off the 1024-sample slots) at
// any level. A selective channel gives the bins unequal means; the sweep reads Good and Moderate too.
void testOfdmAnchorsStillDropped() {
    const int n = framesPerCell();
    ModemConfig cfg = presets::balanced();
    cfg.modulation = Modulation::QPSK;
    cfg.code_rate = CodeRate::R1_2;
    cfg.use_pilots = true;
    StreamingEncoder ofdm;
    ofdm.setMode(protocol::WaveformMode::OFDM_CHIRP);
    ofdm.setOFDMConfig(cfg);
    ofdm.setDataMode(Modulation::QPSK, CodeRate::R1_2);
    MultiCarrierDPSKConfig profile = mc_dpsk_presets::robust();
    profile.mfsk_tones = 16;
    const auto chirp = profile.getChirpConfig();
    const size_t lead = static_cast<size_t>(kFs * (2.0 * chirp.duration_ms + 2.0 * chirp.gap_ms) / 1000.0);
    std::vector<float> air(kFs, 0.0f);
    std::vector<size_t> starts;
    for (int b = 0; b < n; ++b) {
        ofdm.forceNextFrameFullPreamble();
        // A different payload each frame: the window's cells are the frame's own data.
        const auto burst = peakLimited(ofdm.encodeFrameLight(
            v2::ControlFrame::makeAck("ALPHA", "BRAVO", static_cast<uint16_t>(b)).serialize()));
        size_t first = 0;
        while (first < burst.size() && burst[first] == 0.0f) ++first;
        const size_t keep = std::min(burst.size(), first + lead + 9 * 1024 + 6000);
        starts.push_back(air.size() + first + lead);
        air.insert(air.end(), burst.begin(), burst.begin() + static_cast<long>(keep));
        air.resize(air.size() + kFs, 0.0f);
    }
    int total = 0, anchors = 0, anchors_gate = 0, mfsk_visible = 0;
    for (occ::ChannelType ch : {occ::ChannelType::AWGN, occ::ChannelType::GOOD, occ::ChannelType::MODERATE}) {
        const size_t delay = channelDelay(ch, air);
        std::printf("channel delay: %s %zu samples\n", channelName(ch), delay);
        for (float snr : {-3.0f, 0.0f, 3.0f, 6.0f, 10.0f, 20.0f, 30.0f}) {
            const uint64_t seed = 9000u + static_cast<uint64_t>(snr + 50.0f) * 7u + static_cast<uint64_t>(ch);
            const auto rx = throughChannel(air, ch, snr, seed, 0.0f);
            const auto c = judgeBursts(rx, shifted(starts, delay), profile, static_cast<uint32_t>(seed));
            std::printf("OFDM anchor %s %5.1f dB: %d frames, read as an anchor %d (training-only gate %d), "
                        "training visible %d, 16-FSK visible %d\n",
                        channelName(ch), snr, c.frames, c.anchors, c.anchors_training_gate,
                        c.frames - c.invisible, c.mfsk_visible);
            std::fflush(stdout);
            // The fix moves the verdict only on a window the 16-FSK test calls visible.
            CHECK(c.anchors_training_gate - c.anchors <= c.mfsk_visible,
                  "%s %.0f dB: %d anchors lost against the training-only gate, %d 16-FSK-visible windows",
                  channelName(ch), snr, c.anchors_training_gate - c.anchors, c.mfsk_visible);
            // A clear anchor is always seen (BUG-LISTENER-LOCKS-OFDM-CHIRP); below, a faded LTS pair
            // fails as a weak MC-DPSK first frame instead.
            if (snr >= 20.0f) {
                CHECK(c.anchors >= c.frames * 99 / 100, "OFDM anchors at %s %.0f dB read as anchors %d/%d",
                      channelName(ch), snr, c.anchors, c.frames);
            }
            total += c.frames;
            anchors += c.anchors;
            anchors_gate += c.anchors_training_gate;
            mfsk_visible += c.mfsk_visible;
        }
    }
    // The 16-FSK statistic on an OFDM window: its null rate, the test's false-alarm share, at any level.
    const double expect = pgs::kFalseAlarmProbability / 3.0 * static_cast<double>(total);
    const int bound = static_cast<int>(expect + 4.0 * std::sqrt(expect) + 3.0);
    std::printf("OFDM anchors: %d of %d read as anchors (training-only gate %d), 16-FSK visible on %d "
                "(noise share %.1f expected, bound %d)\n", anchors, total, anchors_gate, mfsk_visible, expect,
                bound);
    CHECK(mfsk_visible <= bound, "the 16-FSK statistic read %d of %d OFDM anchors as visible (bound %d)",
          mfsk_visible, total, bound);
}

// Part 3: the 500 Hz profile has no anchor test (its plan carries no OFDM anchor), so nothing there
// can drop a lock as one.
void testNarrowHasNoAnchorTest() {
    CHECK(!pgs::planFor(mc_dpsk_presets::narrowband()).ofdmAnchor(),
          "500 Hz: the MC-DPSK plan carries an OFDM anchor test");
}
}  // namespace

// One part per argument (mfsk, ofdm, decode; none: all): each is its own CTest, so each has its own
// time bound. Together they ran 856 s under coverage on CI (2026-12-10) against one 900 s guard.
int main(int argc, char** argv) {
    setLogLevel(std::getenv("TEST_LOG") ? LogLevel::INFO : LogLevel::ERROR);
    const std::string part = argc > 1 ? argv[1] : "";
    if (!part.empty() && part != "mfsk" && part != "ofdm" && part != "decode") {
        std::printf("unknown part '%s' (mfsk, ofdm, decode)\n", part.c_str());
        return 2;
    }
    if (part.empty() || part == "mfsk") testMfskVerdictSweep();
    if (part.empty() || part == "ofdm") {
        testOfdmAnchorsStillDropped();
        testNarrowHasNoAnchorTest();
    }
    if ((part.empty() || part == "decode") && !std::getenv("ULTRA_ANCHOR_VERDICT_SKIP_DECODE")) {
        testMfskFirstFramesAreNotAnchors();
    }
    std::printf("McDpskAnchorVerdict%s%s: %d/%d passed\n", part.empty() ? "" : " ", part.c_str(),
                g_run - g_failed, g_run);
    return g_failed == 0 && g_run > 0 ? 0 : 1;
}

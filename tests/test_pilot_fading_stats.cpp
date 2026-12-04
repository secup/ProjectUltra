// test_pilot_fading_stats.cpp - the pilot fading statistics are keyed by LOGICAL carrier
// (BUG-PILOT-TEMPORAL-CV-PER-SLOT, 2026-12-04).
//
// Scattered pilots rotate across carriers every symbol. The demodulator's pilot fading stats split
// the band's |H| variation into a frequency part (how the carriers' mean |H| differ) and a time part
// (how each carrier's own readings move over the frame). Keyed by pilot SLOT, a slot visited a
// different carrier each symbol, so a static frequency-selective channel read as time variation.
//
// What must hold, and why:
//  1. A STATIC two-path channel (1 ms, ITU Moderate's spacing: a notch every 1 kHz, |H| 0.3..1.7) at
//     30 dB reads its selectivity in the frequency part and (almost) none in the time part - it does
//     not move. Keyed by slot it read a time CV of ~the frequency CV.
//  2. A channel that MOVES within the frame (ITU-R F.1487 Poor: 1 Hz Doppler) reads more time
//     variation than the static one: the time part still sees motion.
// Production consumer of the split: the static-selectivity corroboration that keeps a decoded frame's
// fading sample when its LTS timing reads far off (streaming_ofdm_decode.cpp,
// hasCleanFadingMeasurementTiming). The public fading index of coherent modes comes from the LTS.

#include "gui/modem/streaming_decoder.hpp"
#include "gui/modem/streaming_encoder.hpp"
#include "ota_channel_core/channel.hpp"
#include "ota_channel_core/models.hpp"
#include "protocol/frame_v2.hpp"
#include "ultra/logging.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "ultra/types.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
using Bytes = std::vector<uint8_t>;

namespace {

int g_fail = 0;
void check(bool ok, const char* msg) {
    std::printf("%s: %s\n", ok ? "ok" : "FAIL", msg);
    if (!ok) ++g_fail;
}

ModemConfig geometry(Modulation mod, CodeRate rate) {
    ModemConfig cfg;
    cfg.fft_size = 1024;
    cfg.num_carriers = 59;
    cfg.sample_rate = 48000;
    cfg.center_freq = 1500.0f;
    cfg.cp_mode = CyclicPrefixMode::LONG;
    cfg.modulation = mod;
    cfg.code_rate = rate;
    cfg.use_pilots = true;
    cfg.pilot_spacing = ofdm_link_adaptation::recommendedPilotSpacing(mod, rate);
    return cfg;
}

enum class Channel { STATIC_TWO_PATH, POOR };

struct Reading {
    bool valid = false;
    float frequency_cv = 0.0f;
    float temporal_cv = 0.0f;
};

Reading decodeOne(Channel ch, uint32_t seed) {
    constexpr Modulation kMod = Modulation::QPSK;
    constexpr CodeRate kRate = CodeRate::R1_2;
    Bytes payload(400);
    for (size_t i = 0; i < payload.size(); ++i) payload[i] = static_cast<uint8_t>(i * 37 + seed);
    const auto frame = v2::makeFixedDataFrame("ALPHA", "BRAVO", 7, payload, kRate);
    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::OFDM_CHIRP);
    encoder.setOFDMConfig(geometry(kMod, kRate));
    encoder.setDataMode(kMod, kRate);
    auto samples = encoder.encodeFrame(frame.serialize());
    if (samples.empty()) return {};

    std::vector<float> audio(48000, 0.0f);
    audio.insert(audio.end(), samples.begin(), samples.end());
    audio.resize(audio.size() + 96000, 0.0f);
    constexpr float kSnrDb = 30.0f;
    if (ch == Channel::STATIC_TWO_PATH) {
        // y[n] = x[n] + 0.7 x[n - 1 ms]: |H| from 0.3 to 1.7, a notch every 1 kHz, never moving.
        constexpr size_t kDelay = 48;
        std::vector<float> multipath(audio.size(), 0.0f);
        for (size_t n = 0; n < audio.size(); ++n) {
            multipath[n] = audio[n] + (n >= kDelay ? 0.7f * audio[n - kDelay] : 0.0f);
        }
        ota_channel_core::SimulatedChannel channel;
        channel.setSeed(seed);
        channel.configure(kSnrDb, ota_channel_core::ChannelType::AWGN);
        channel.setTxBurstNormalizationEnabled(false);
        channel.transmitFromA(multipath);
        audio = channel.receiveForB(multipath.size());
    } else {
        ota_channel_core::WattersonChannelModel model(ota_channel_core::itu_r_f1487::poor(kSnrDb), seed);
        std::vector<float> faded;
        model.process(audio, 0, faded);
        audio = std::move(faded);
    }

    StreamingDecoder decoder;
    decoder.setLogPrefix("PILOTSTATS");
    decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP, geometry(kMod, kRate), kMod, kRate);
    decoder.setKnownCFO(0.0f);
    constexpr size_t kChunk = 4800;
    for (size_t pos = 0; pos < audio.size(); pos += kChunk) {
        decoder.feedAudio(audio.data() + pos, std::min(kChunk, audio.size() - pos));
        decoder.processBuffer();
    }
    Reading r;
    while (decoder.hasFrame()) {
        auto result = decoder.getFrame();
        if (result.is_ping || !result.success) continue;
        r.valid = true;
        r.frequency_cv = result.pilot_frequency_cv;
        r.temporal_cv = result.pilot_temporal_cv;
    }
    return r;
}

}  // namespace

int main() {
    setLogLevel(LogLevel::WARN);
    std::printf("=== pilot fading statistics keyed by logical carrier ===\n");
    float static_worst_temporal = 0.0f, static_least_freq = 1e9f;
    int static_frames = 0;
    std::vector<float> poor_temporal;
    for (uint32_t seed = 1; seed <= 6; ++seed) {
        const Reading s = decodeOne(Channel::STATIC_TWO_PATH, seed);
        if (s.valid) {
            ++static_frames;
            static_worst_temporal = std::max(static_worst_temporal, s.temporal_cv);
            static_least_freq = std::min(static_least_freq, s.frequency_cv);
            std::printf("static two-path seed %u: frequency CV %.3f, time CV %.3f\n", seed, s.frequency_cv,
                        s.temporal_cv);
        }
        const Reading p = decodeOne(Channel::POOR, seed);
        if (p.valid) {
            poor_temporal.push_back(p.temporal_cv);
            std::printf("ITU Poor seed %u: frequency CV %.3f, time CV %.3f\n", seed, p.frequency_cv,
                        p.temporal_cv);
        }
    }
    check(static_frames >= 5, "the static two-path frames decode");
    check(static_least_freq > 0.25f, "a static two-path channel reads its selectivity as frequency CV");
    check(static_worst_temporal < 0.08f, "a static two-path channel reads (almost) no time variation");
    std::sort(poor_temporal.begin(), poor_temporal.end());
    check(poor_temporal.size() >= 3, "ITU Poor frames decode");
    if (!poor_temporal.empty()) {
        const float median = poor_temporal[poor_temporal.size() / 2];
        std::printf("ITU Poor median time CV %.3f (static worst %.3f)\n", median, static_worst_temporal);
        check(median > 2.0f * static_worst_temporal, "a moving (ITU Poor) channel reads more time variation");
    }
    std::printf(g_fail == 0 ? "PASS\n" : "FAIL: %d check(s)\n", g_fail);
    return g_fail == 0 ? 0 : 1;
}

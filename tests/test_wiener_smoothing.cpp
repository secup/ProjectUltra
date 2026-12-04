// test_wiener_smoothing.cpp
//
// Two-sided (smoothing) pilot interpolation (src/ofdm/wiener_smoothing.hpp,
// OFDMDemodulator::Impl::prefillWienerPilots): before a frame's data symbols are equalized, every
// pilot of the frame enters the Wiener history, so each cell is estimated from pilots on both sides
// of it instead of predicted from past pilots alone; the same pre-pass sets the frame's Doppler prior
// from its own pilots. The only estimator since 2026-12-04 (its A/B switches ULTRA_WIENER_SMOOTHING
// and ULTRA_WIENER_DOPPLER_EST were deleted, and with them this test's on/off comparisons; the
// measured gains are in wiener_smoothing.hpp).
//
// What must hold on the production path, and why:
//  1. On a channel that moves within a frame (ITU-R F.1487 Poor: 1 Hz Doppler, 2 ms; Moderate: 0.5 Hz,
//     1 ms) at high SNR - where the estimate, not the noise, limits the frame - the frames decode.
//  2. On a channel that holds still (AWGN) the dense frames decode: the pre-pass must leave the mixer
//     and CFO phase exactly where the equalizing pass expects them - a phase slip would show here first.

#include "gui/modem/streaming_decoder.hpp"
#include "gui/modem/streaming_encoder.hpp"
#include "ota_channel_core/channel.hpp"
#include "ota_channel_core/models.hpp"
#include "protocol/frame_v2.hpp"
#include "ultra/logging.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "ultra/types.hpp"

#include <cmath>
#include <cstdio>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
using Bytes = std::vector<uint8_t>;

namespace {

int g_fail = 0;
#define CHECK(cond, msg)                                         \
    do {                                                         \
        if (!(cond)) {                                           \
            std::printf("FAIL: %s\n", msg);                      \
            ++g_fail;                                            \
        } else {                                                 \
            std::printf("ok: %s\n", msg);                        \
        }                                                        \
    } while (0)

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

enum class Channel { AWGN, MODERATE, POOR };

// Mean decision-directed EVM SNR of the frame's decoded copies (NaN if none decoded).
float frameEvmDb(Channel ch, float snr_db, uint32_t seed, Modulation mod, CodeRate rate) {
    Bytes payload(200);
    for (size_t i = 0; i < payload.size(); ++i) payload[i] = static_cast<uint8_t>(i * 37 + seed);
    const auto frame = v2::makeFixedDataFrame("ALPHA", "BRAVO", 7, payload, rate);
    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::OFDM_CHIRP);
    encoder.setOFDMConfig(geometry(mod, rate));
    encoder.setDataMode(mod, rate);
    auto samples = encoder.encodeFrame(frame.serialize());
    if (samples.empty()) return std::nanf("");

    std::vector<float> audio(48000, 0.0f);
    audio.insert(audio.end(), samples.begin(), samples.end());
    audio.resize(audio.size() + 96000, 0.0f);
    if (ch == Channel::AWGN) {
        ota_channel_core::SimulatedChannel channel;
        channel.setSeed(seed);
        channel.configure(snr_db, ota_channel_core::ChannelType::AWGN);
        channel.setTxBurstNormalizationEnabled(false);
        channel.transmitFromA(audio);
        audio = channel.receiveForB(audio.size());
    } else {
        ota_channel_core::WattersonChannelModel model(
            ch == Channel::POOR ? ota_channel_core::itu_r_f1487::poor(snr_db)
                                : ota_channel_core::itu_r_f1487::moderate(snr_db),
            seed);
        std::vector<float> faded;
        model.process(audio, 0, faded);
        audio = std::move(faded);
    }

    StreamingDecoder decoder;
    decoder.setLogPrefix("SMOOTH");
    decoder.setConnectedOFDMMode(protocol::WaveformMode::OFDM_CHIRP, geometry(mod, rate), mod, rate);
    decoder.setKnownCFO(0.0f);
    constexpr size_t kChunk = 4800;
    for (size_t pos = 0; pos < audio.size(); pos += kChunk) {
        decoder.feedAudio(audio.data() + pos, std::min(kChunk, audio.size() - pos));
        decoder.processBuffer();
    }
    double sum = 0.0;
    int n = 0;
    while (decoder.hasFrame()) {
        auto result = decoder.getFrame();
        if (result.is_ping || !result.success) continue;
        if (result.has_evm_snr_db && std::isfinite(result.evm_snr_db)) {
            sum += result.evm_snr_db;
            ++n;
        }
    }
    return n > 0 ? static_cast<float>(sum / n) : std::nanf("");
}

struct Run {
    double mean_evm_db = 0.0;
    int decoded = 0;  // seeds whose frame decoded (with an EVM reading)
};

Run decodeSeeds(Channel ch, float snr_db, Modulation mod, CodeRate rate, int seeds) {
    Run r;
    for (int s = 1; s <= seeds; ++s) {
        const float evm = frameEvmDb(ch, snr_db, static_cast<uint32_t>(s), mod, rate);
        if (!std::isfinite(evm)) continue;
        r.mean_evm_db += evm;
        ++r.decoded;
    }
    if (r.decoded > 0) r.mean_evm_db /= r.decoded;
    return r;
}

}  // namespace

int main() {
    setLogLevel(LogLevel::ERROR);
    std::printf("=== Two-sided Wiener pilot smoothing ===\n");

    // 1. A channel that moves within the frame.
    {
        const Run poor = decodeSeeds(Channel::POOR, 30.0f, Modulation::QPSK, CodeRate::R1_2, 6);
        std::printf("ITU Poor 30 dB QPSK R1/2: %d of 6 seeds decoded, mean frame EVM %.2f dB\n",
                    poor.decoded, poor.mean_evm_db);
        CHECK(poor.decoded >= 4, "Poor: frames decode with an EVM reading");
        const Run mod = decodeSeeds(Channel::MODERATE, 30.0f, Modulation::QPSK, CodeRate::R1_2, 6);
        std::printf("ITU Moderate 30 dB QPSK R1/2: %d of 6 seeds decoded, mean frame EVM %.2f dB\n",
                    mod.decoded, mod.mean_evm_db);
        CHECK(mod.decoded >= 4, "Moderate: frames decode with an EVM reading");
    }

    // 2. A channel that holds still: a phase slip from the pre-pass (mixer / CFO phase not restored)
    //    would break the dense frames here first.
    {
        const Run awgn = decodeSeeds(Channel::AWGN, 20.0f, Modulation::QAM16, CodeRate::R2_3, 4);
        std::printf("AWGN 20 dB 16QAM R2/3: %d of 4 seeds decoded, mean frame EVM %.2f dB\n",
                    awgn.decoded, awgn.mean_evm_db);
        CHECK(awgn.decoded >= 3, "AWGN: 16QAM frames decode (no phase slip from the pre-pass)");
    }

    std::printf(g_fail == 0 ? "PASS\n" : "FAIL: %d check(s)\n", g_fail);
    return g_fail == 0 ? 0 : 1;
}

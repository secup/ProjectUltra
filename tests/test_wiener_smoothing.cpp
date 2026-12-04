// test_wiener_smoothing.cpp
//
// Two-sided (smoothing) pilot interpolation (ofdm_wiener::wienerSmoothingEnabled,
// OFDMDemodulator::Impl::prefillWienerPilots): before a frame's data symbols are equalized, every
// pilot of the frame enters the Wiener history, so each cell is estimated from pilots on both sides
// of it instead of predicted from past pilots alone.
//
// What must hold, and why:
//  1. On a channel that moves within a frame (ITU-R F.1487 Poor: 1 Hz Doppler, 2 ms; Moderate: 0.5 Hz,
//     1 ms) at high SNR - where the estimate, not the noise, limits the frame - the decoded frames'
//     decision-directed EVM rises: interpolation between pilots beats prediction past the last one.
//     Same seeds both arms, so each pair sees the same fade realization.
//  2. On a channel that holds still (AWGN) nothing moves between pilots: the frames' EVM may not fall
//     (the pre-pass must leave the mixer and CFO phase exactly where the equalizing pass expects them -
//     a phase slip would show here first).
// The evidence that motivated it (measure_ack_fer, 100 frames a point, 2026-12-03): 500 Hz Moderate
// 22 dB 16QAM R3/4 FER 42 -> 22 %, wideband Poor 15 dB QPSK R1/2 68 -> 54 %.

#include "gui/modem/streaming_decoder.hpp"
#include "gui/modem/streaming_encoder.hpp"
#include "ofdm/wiener_smoothing.hpp"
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

// Mean decision-directed EVM SNR of the frame's decode (NaN if it produced none).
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
        if (result.is_ping) continue;
        if (result.has_evm_snr_db && std::isfinite(result.evm_snr_db)) {
            sum += result.evm_snr_db;
            ++n;
        }
    }
    if (n > 0) return static_cast<float>(sum / n);
    if (decoder.hasLastEvmSnr()) return decoder.getLastEvmSnrDb();
    return std::nanf("");
}

struct Pair {
    double off = 0.0, on = 0.0;
    int n = 0;
};

Pair comparePaired(Channel ch, float snr_db, Modulation mod, CodeRate rate, int seeds) {
    Pair p;
    for (int s = 1; s <= seeds; ++s) {
        ofdm_wiener::setWienerSmoothingForTesting(0);
        const float off = frameEvmDb(ch, snr_db, static_cast<uint32_t>(s), mod, rate);
        ofdm_wiener::setWienerSmoothingForTesting(1);
        const float on = frameEvmDb(ch, snr_db, static_cast<uint32_t>(s), mod, rate);
        if (!std::isfinite(off) || !std::isfinite(on)) continue;
        p.off += off;
        p.on += on;
        ++p.n;
    }
    ofdm_wiener::setWienerSmoothingForTesting(-1);
    if (p.n > 0) {
        p.off /= p.n;
        p.on /= p.n;
    }
    return p;
}

}  // namespace

int main() {
    setLogLevel(LogLevel::ERROR);
    std::printf("=== Two-sided Wiener pilot smoothing ===\n");

    // 1. A channel that moves within the frame: interpolation beats prediction.
    {
        const Pair poor = comparePaired(Channel::POOR, 30.0f, Modulation::QPSK, CodeRate::R1_2, 6);
        std::printf("ITU Poor 30 dB QPSK R1/2: mean frame EVM %.2f -> %.2f dB over %d seeds\n",
                    poor.off, poor.on, poor.n);
        CHECK(poor.n >= 4, "Poor: frames decoded with an EVM reading in both arms");
        CHECK(poor.on - poor.off >= 0.5, "Poor: smoothing raises the mean frame EVM by >= 0.5 dB");
        const Pair mod = comparePaired(Channel::MODERATE, 30.0f, Modulation::QPSK, CodeRate::R1_2, 6);
        std::printf("ITU Moderate 30 dB QPSK R1/2: mean frame EVM %.2f -> %.2f dB over %d seeds\n",
                    mod.off, mod.on, mod.n);
        CHECK(mod.n >= 4, "Moderate: frames decoded with an EVM reading in both arms");
        CHECK(mod.on - mod.off >= 0.5, "Moderate: smoothing raises the mean frame EVM by >= 0.5 dB");
    }

    // 2. A channel that holds still: no change beyond the estimate's own scatter.
    {
        const Pair awgn = comparePaired(Channel::AWGN, 20.0f, Modulation::QAM16, CodeRate::R2_3, 4);
        std::printf("AWGN 20 dB 16QAM R2/3: mean frame EVM %.2f -> %.2f dB over %d seeds\n",
                    awgn.off, awgn.on, awgn.n);
        CHECK(awgn.n >= 3, "AWGN: frames decoded with an EVM reading in both arms");
        // A phase slip from the pre-pass (mixer / CFO phase not restored) would LOWER the EVM; with the
        // per-frame Doppler estimate (part of the pre-pass) a still channel also keeps more averaging.
        CHECK(awgn.on >= awgn.off - 0.3,
              "AWGN: smoothing does not lower the mean frame EVM (no phase slip)");
    }

    // 3. The per-frame Doppler estimate (ofdm_wiener::wienerDopplerEstimateEnabled) on top of smoothing:
    //    a still channel with a residual CFO (the frame's 7.3 Hz dial is corrected to a residual) must
    //    not lose EVM - the estimate reads the COMPLEX correlation, so rotation counts as motion - and a
    //    moving channel must not either (its correlation keeps the robust prior).
    {
        auto evm_with = [](Channel ch, float snr, Modulation mod, CodeRate rate, int est) {
            ofdm_wiener::setWienerSmoothingForTesting(1);
            ofdm_wiener::setWienerDopplerEstimateForTesting(est);
            double sum = 0.0;
            int n = 0;
            for (uint32_t s = 1; s <= 4; ++s) {
                const float e = frameEvmDb(ch, snr, s, mod, rate);
                if (std::isfinite(e)) { sum += e; ++n; }
            }
            ofdm_wiener::setWienerDopplerEstimateForTesting(-1);
            ofdm_wiener::setWienerSmoothingForTesting(-1);
            return n > 0 ? sum / n : std::nan("");
        };
        const double awgn_off = evm_with(Channel::AWGN, 20.0f, Modulation::QAM16, CodeRate::R2_3, 0);
        const double awgn_on = evm_with(Channel::AWGN, 20.0f, Modulation::QAM16, CodeRate::R2_3, 1);
        std::printf("AWGN 20 dB 16QAM R2/3, Doppler estimate off/on: %.2f / %.2f dB\n", awgn_off, awgn_on);
        CHECK(awgn_on >= awgn_off - 0.1, "AWGN: the Doppler estimate never lowers the frame EVM");
        const double mod_off = evm_with(Channel::MODERATE, 30.0f, Modulation::QPSK, CodeRate::R1_2, 0);
        const double mod_on = evm_with(Channel::MODERATE, 30.0f, Modulation::QPSK, CodeRate::R1_2, 1);
        std::printf("ITU Moderate 30 dB QPSK R1/2, Doppler estimate off/on: %.2f / %.2f dB\n", mod_off, mod_on);
        CHECK(mod_on >= mod_off - 0.3, "Moderate: the Doppler estimate costs no EVM on a moving channel");
    }

    std::printf(g_fail == 0 ? "PASS\n" : "FAIL: %d check(s)\n", g_fail);
    return g_fail == 0 ? 0 : 1;
}

// test_ofdm_mirror_image.cpp - BUG-OFDM-RX-MIRROR-IMAGE
//
// The OFDM receiver mixes a REAL input down and takes its FFT: the input's negative-frequency half
// lands 2 x (center + CFO) below the band. At 0 Hz CFO it falls on bins orthogonal to the carriers;
// at any other CFO it is off-grid and its Dirichlet tails leak into every carrier, the lowest most.
// Before the fix a 50 dB channel with the transmitter 7 Hz off read 21 dB on the lowest wideband
// carrier (frame EVM 27 dB instead of 45), 12 Hz read 18 dB: every real QSO has a dial offset, and
// the gate runs at 7.3 Hz.
//
// The pin: the real StreamingEncoder (transmitter synthesized at 1500 + D Hz: no channel-model
// frequency shift, so nothing but the receiver is under test) -> AWGN 50 dB -> the real
// StreamingDecoder holding the true CFO. Every carrier's decision-directed reading must stay within
// 3 dB of the same frame at 0 Hz, wideband and 500 Hz, at offsets that put the image a quarter to a
// half bin off the grid. Before the fix: wideband 7 / 12 Hz EVM 27.1 / 25.4 dB (45.2 at 0 Hz),
// lowest carriers 21-22 / 18-19; 500 Hz 3 / 5 Hz 41.5 / 39.1 (52.9). (At 500 Hz the synthesized
// offset stays below 6 Hz: the receiver does not acquire that synthetic case, old receiver and new
// alike, while a 6 Hz channel shift of the whole burst decodes.)

#include "gui/modem/streaming_decoder.hpp"
#include "gui/modem/streaming_encoder.hpp"
#include "ota_channel_core/channel.hpp"
#include "protocol/connection_policy.hpp"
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
namespace occ = ultra::ota_channel_core;

namespace {

constexpr uint32_t kFs = 48000;
constexpr size_t kChunk = 4800;

struct Reading {
    int frames = 0;
    double evm_db = 0.0;
    double min_carrier_db = 1e9;
    double low3_db = 0.0;  // mean of the three lowest-frequency carriers
};

ModemConfig geometry(protocol::WaveformMode wf) {
    ModemConfig cfg = wf == protocol::WaveformMode::OFDM_NARROW ? presets::narrowbandOFDM()
                                                                 : presets::balanced();
    cfg.sample_rate = kFs;
    cfg.modulation = Modulation::QPSK;
    cfg.code_rate = CodeRate::R1_2;
    cfg.use_pilots = true;
    cfg.pilot_spacing = ofdm_link_adaptation::recommendedPilotSpacing(cfg.modulation, cfg.code_rate);
    return cfg;
}

Reading measure(protocol::WaveformMode wf, int offset_hz) {
    const ModemConfig cfg = geometry(wf);
    const int cw = protocol::connection_policy::recommendCWCount(cfg.modulation, cfg.code_rate, wf);
    ModemConfig tx_cfg = cfg;
    tx_cfg.center_freq = static_cast<uint32_t>(static_cast<int>(cfg.center_freq) + offset_hz);

    StreamingEncoder enc;
    enc.setMode(wf);
    enc.setOFDMConfig(tx_cfg);
    enc.setDataMode(cfg.modulation, cfg.code_rate);
    enc.setFixedFrameCodewords(cw);

    StreamingDecoder dec;
    dec.setLogPrefix("MIRROR");
    dec.setConnectedOFDMMode(wf, cfg, cfg.modulation, cfg.code_rate);
    dec.setFixedFrameCodewords(cw);

    occ::SimulatedChannel ch;
    ch.setTxBurstNormalizationEnabled(false);
    ch.setSeed(11);
    ch.configure(50.0f, occ::ChannelType::AWGN);

    auto pump = [&](size_t n) {
        for (size_t done = 0; done < n;) {
            const size_t take = std::min(kChunk, n - done);
            auto rx = ch.receiveForB(take);
            dec.feedAudio(rx.data(), rx.size());
            dec.processBuffer();
            done += take;
        }
    };
    ch.transmitFromA(std::vector<float>(kFs, 0.0f));
    pump(kFs);

    Reading out;
    double evm_sum = 0.0, low_sum = 0.0;
    for (int f = 0; f < 2; ++f) {
        std::vector<uint8_t> payload(24);
        for (size_t i = 0; i < payload.size(); ++i) payload[i] = static_cast<uint8_t>(37 * i + 11 * f);
        const auto frame = v2::makeFixedDataFrame("ALPHA", "BRAVO", static_cast<uint16_t>(f + 1), payload,
                                                  cfg.code_rate, cw);
        auto tx = enc.encodeFrame(frame.serialize());
        float peak = 0.0f;
        for (float v : tx) peak = std::max(peak, std::abs(v));
        if (peak > 0.0f) for (float& v : tx) v *= 0.8f / peak;
        dec.setKnownCFO(static_cast<float>(offset_hz));
        dec.expectFullOFDMAnchorOnce();
        dec.announceChirpAnchorOnce();
        ch.transmitFromA(tx);
        pump(tx.size() + 4 * kChunk);
        ch.transmitFromA(std::vector<float>(kFs / 2, 0.0f));
        pump(kFs / 2);
        while (dec.hasFrame()) {
            const auto r = dec.getFrame();
            if (!r.success || !r.has_evm_snr_db || !r.frame_carriers.measured()) continue;
            // Readings are in FFT-bin order: bins 1..npos are the carriers above DC, the rest below.
            const auto& c = r.frame_carriers.carriers;
            const size_t n = c.size(), npos = (n + 1) / 2;
            std::vector<double> by_freq;
            for (size_t i = npos; i < n; ++i) by_freq.push_back(c[i].reading_db);
            for (size_t i = 0; i < npos; ++i) by_freq.push_back(c[i].reading_db);
            for (double v : by_freq) out.min_carrier_db = std::min(out.min_carrier_db, v);
            low_sum += (by_freq[0] + by_freq[1] + by_freq[2]) / 3.0;
            evm_sum += r.evm_snr_db;
            ++out.frames;
        }
    }
    if (out.frames > 0) {
        out.evm_db = evm_sum / out.frames;
        out.low3_db = low_sum / out.frames;
    }
    return out;
}

}  // namespace

int main() {
    setLogLevel(LogLevel::ERROR);
    int failures = 0;
    struct Case {
        protocol::WaveformMode wf;
        const char* name;
        int offsets[2];  // the image 0.26-0.51 bin off the grid
    };
    const Case cases[] = {
        {protocol::WaveformMode::OFDM_CHIRP, "wideband", {7, 12}},
        {protocol::WaveformMode::OFDM_NARROW, "500 Hz", {3, 5}},
    };
    for (const auto& k : cases) {
        const Reading ref = measure(k.wf, 0);
        std::printf("%-8s   0 Hz: frames %d EVM %.1f dB, lowest carriers %.1f, min carrier %.1f\n", k.name,
                    ref.frames, ref.evm_db, ref.low3_db, ref.min_carrier_db);
        if (ref.frames < 2 || ref.evm_db < 38.0) {
            std::printf("FAIL: %s reference at 0 Hz did not decode clean\n", k.name);
            ++failures;
            continue;
        }
        for (int d : k.offsets) {
            const Reading r = measure(k.wf, d);
            const bool ok = r.frames == ref.frames && r.evm_db >= ref.evm_db - 3.0 &&
                            r.low3_db >= ref.low3_db - 3.0 && r.min_carrier_db >= ref.min_carrier_db - 3.0;
            std::printf("%-8s %3d Hz: frames %d EVM %.1f dB, lowest carriers %.1f, min carrier %.1f  %s\n",
                        k.name, d, r.frames, r.evm_db, r.low3_db, r.min_carrier_db, ok ? "ok" : "FAIL");
            if (!ok) ++failures;
        }
    }
    if (failures) {
        std::printf("FAIL: %d case(s): the receiver's per-carrier SNR depends on the CFO "
                    "(BUG-OFDM-RX-MIRROR-IMAGE)\n", failures);
        return 1;
    }
    std::printf("PASS: per-carrier SNR flat in CFO, wideband and 500 Hz\n");
    return 0;
}

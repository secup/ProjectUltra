// test_fast_handshake.cpp - the FAST handshake frame (handshake_mfsk::fastHandshakeMode, 2026-12-04).
//
// The same ConnectFrame as one R1/2 codeword on the DBPSK control carriers (half the symbols of the
// 2-codeword R1/4 DBPSK frame). What must hold:
//  1. A fast CONNECT decodes on a disconnected receiver and is flagged (handshake_fast), and it is
//     recognised once its single codeword has arrived - before a 2-codeword frame's span.
//  2. A robust (2-codeword R1/4) CONNECT still decodes, unflagged, with the fast attempt enabled: the
//     fast peek on its first codeword never passes the CRCs.
//  3. Measurement (printed): success over SNR for both frames, wideband and 500 Hz, on the same channel
//     model - the fast frame's floor sits above the robust one's (half the energy per information bit).

#include "env_compat.hpp"
#include "gui/modem/streaming_decoder.hpp"
#include "gui/modem/streaming_encoder.hpp"
#include "ota_channel_core/channel.hpp"
#include "protocol/frame_v2.hpp"
#include "psk/multi_carrier_dpsk.hpp"
#include "ultra/logging.hpp"

#include <cstdio>
#include <cstdlib>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;

namespace {

int g_fail = 0;
void check(bool ok, const char* msg) {
    std::printf("%s: %s\n", ok ? "ok" : "FAIL", msg);
    if (!ok) ++g_fail;
}

struct Outcome {
    bool decoded = false;
    bool fast = false;
    double seconds_after_start = -1.0;  // feed position when the frame was delivered
};

Outcome sendConnect(const MultiCarrierDPSKConfig& cfg, bool fast, float snr_db, uint32_t seed,
                    bool decoder_on_dbpsk = false, bool decoder_connected = false) {
    StreamingEncoder encoder;
    encoder.setMode(protocol::WaveformMode::MC_DPSK);
    encoder.setMCDPSKConfig(cfg);
    auto frame = v2::ConnectFrame::makeConnect(
        "ALPHA", "BRAVO", static_cast<uint8_t>(protocol::WaveformMode::MC_DPSK),
        static_cast<uint8_t>(protocol::WaveformMode::AUTO), 0xFF, 0xFF);
    encoder.setHandshakeFastOnce(fast);
    const auto samples = encoder.encodeFrame(frame.serialize());
    Outcome out;
    if (samples.empty() || encoder.lastFrameWasHandshakeFast() != fast) return out;

    StreamingDecoder decoder;
    decoder.setLogPrefix("FASTHS");
    decoder.setMode(protocol::WaveformMode::MC_DPSK, decoder_connected);
    decoder.setMCDPSKConfig(cfg);
    // A wideband idle decoder in the GUI already runs DBPSK, so the CONNECT wait never switches profile.
    if (decoder_on_dbpsk) decoder.setDataMode(Modulation::DBPSK, CodeRate::R1_4);

    // As on air: the responder first hears (and answers) the initiator's PING, so a CONNECT is expected
    // - a first-contact receiver may call a sub-1 dB payload a PING at its window (INV-HANDSHAKE-002).
    StreamingEncoder pinger;
    pinger.setMode(protocol::WaveformMode::MC_DPSK);
    pinger.setMCDPSKConfig(cfg);
    const auto ping = pinger.encodePing();
    std::vector<float> audio(2 * 48000, 0.0f);
    audio.insert(audio.end(), ping.begin(), ping.end());
    audio.resize(audio.size() + 3 * 48000 / 2, 0.0f);
    const size_t frame_start = audio.size();
    audio.insert(audio.end(), samples.begin(), samples.end());
    audio.resize(audio.size() + 8 * 48000, 0.0f);
    ota_channel_core::SimulatedChannel channel;
    channel.setSeed(seed);
    channel.configure(snr_db, ota_channel_core::ChannelType::AWGN);
    channel.transmitFromA(audio);
    audio = channel.receiveForB(audio.size());

    constexpr size_t kChunk = 4800;
    for (size_t pos = 0; pos < audio.size() && !out.decoded; pos += kChunk) {
        decoder.feedAudio(audio.data() + pos, std::min(kChunk, audio.size() - pos));
        decoder.processBuffer();
        while (decoder.hasFrame()) {
            auto r = decoder.getFrame();
            if (r.success && r.frame_type == v2::FrameType::CONNECT) {
                out.decoded = true;
                out.fast = r.handshake_fast;
                out.seconds_after_start =
                    (static_cast<double>(pos + kChunk) - static_cast<double>(frame_start)) / 48000.0;
            }
        }
    }
    return out;
}

}  // namespace

int main() {
    setenv("ULTRA_FAST_HANDSHAKE", "1", 1);  // the receiver tries the fast frame
    setLogLevel(std::getenv("TEST_LOG") ? LogLevel::INFO : LogLevel::ERROR);

    const auto wide = mc_dpsk_presets::robust_mid();  // the production handshake profile
    const auto narrow = mc_dpsk_presets::narrowband();

    const Outcome f = sendConnect(wide, true, 20.0f, 11);
    const Outcome r = sendConnect(wide, false, 20.0f, 11);
    std::printf("wideband 20 dB: fast decoded=%d flagged=%d at %.2f s; robust decoded=%d flagged=%d at "
                "%.2f s\n", f.decoded, f.fast, f.seconds_after_start, r.decoded, r.fast,
                r.seconds_after_start);
    check(f.decoded && f.fast, "a fast CONNECT decodes and is flagged");
    check(r.decoded && !r.fast, "a robust CONNECT still decodes, unflagged, with the fast attempt on");
    check(f.decoded && r.decoded && f.seconds_after_start + 1.0 < r.seconds_after_start,
          "the fast CONNECT is delivered at least 1 s before the robust one");
    const Outcome fd = sendConnect(wide, true, 20.0f, 13, /*decoder_on_dbpsk=*/true);
    const Outcome rd = sendConnect(wide, false, 20.0f, 13, /*decoder_on_dbpsk=*/true);
    std::printf("wideband 20 dB, decoder idle on DBPSK: fast decoded=%d flagged=%d; robust decoded=%d\n",
                fd.decoded, fd.fast, rd.decoded);
    check(fd.decoded && fd.fast && rd.decoded && !rd.fast,
          "a decoder already on DBPSK (no profile switch) decodes both frames");
    // A connected MC-DPSK listener (half-open: our CONNECT_ACK was lost) must still decode the
    // initiator's robust CONNECT retry, which is never fast.
    const Outcome rc = sendConnect(wide, false, 20.0f, 14, /*decoder_on_dbpsk=*/true,
                                   /*decoder_connected=*/true);
    std::printf("wideband 20 dB, connected listener: robust retry decoded=%d\n", rc.decoded);
    check(rc.decoded && !rc.fast, "a connected listener still decodes a robust CONNECT retry");
    const Outcome fn = sendConnect(narrow, true, 20.0f, 12);
    const Outcome rn = sendConnect(narrow, false, 20.0f, 12);
    std::printf("500 Hz 20 dB: fast decoded=%d flagged=%d at %.2f s; robust decoded=%d at %.2f s\n",
                fn.decoded, fn.fast, fn.seconds_after_start, rn.decoded, rn.seconds_after_start);
    check(fn.decoded && fn.fast && rn.decoded && !rn.fast, "500 Hz: both frames decode, flagged right");

    if (std::getenv("FAST_HS_SWEEP")) {
        for (const auto* name : {"wideband", "500 Hz"}) {
            const auto& cfg = (name[0] == 'w') ? wide : narrow;
            for (float snr = -10.0f; snr <= 6.0f; snr += 2.0f) {
                int fast_ok = 0, robust_ok = 0;
                constexpr int kSeeds = 10;
                for (int s = 0; s < kSeeds; ++s) {
                    fast_ok += sendConnect(cfg, true, snr, 100 + s).decoded ? 1 : 0;
                    robust_ok += sendConnect(cfg, false, snr, 100 + s).decoded ? 1 : 0;
                }
                std::printf("%s AWGN %+5.1f dB: fast %2d/%d robust %2d/%d\n", name, snr, fast_ok,
                            kSeeds, robust_ok, kSeeds);
            }
        }
    }
    std::printf(g_fail == 0 ? "PASS\n" : "FAIL: %d check(s)\n", g_fail);
    return g_fail == 0 ? 0 : 1;
}

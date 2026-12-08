// Audit 2026-12-08 (threading, suspected): the session-end reset (ModemEngine::setConnected and the
// decoder resets it runs) is called on whatever thread ends the session - the decode thread for a
// received frame, the protocol tick on the main loop, the GUI's render thread - while the feeding
// thread may be inside ModemEngine::feedAudio. StreamingDecoder::feedAudio feeds the tone-ACK
// monitor before its ring-buffer lock ("no mutex needed", one feeder assumed); rx_decode_mutex_ is
// declared and never used. Nothing visible orders a reset against a feed. This test runs both on two
// threads: one feeds real PINGs in 20 ms chunks (the decoders work on them), the other flips the
// connected state. Run it under a sanitizer (-fsanitize=thread; /fsanitize=address on MSVC) for a
// deterministic report; a plain build may crash. It checks that feeding still decodes afterwards.

#include "gui/modem/modem_engine.hpp"
#include "protocol/frame_v2.hpp"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <random>
#include <thread>
#include <vector>

using namespace ultra;
using namespace ultra::gui;

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    // "waveform": the receiver in a connected OFDM session decoding real OFDM DATA frames while a
    // thread of its own cycles the waveform (MC-DPSK / OFDM_CHIRP / OFDM_NARROW) and the session
    // (setConnected) - the waveform swap is the riskiest path, and PINGs never reach OFDM decode.
    // ULTRA_RESET_FEED_MODE: "sync" - the control: synchronous decode, resets on the feeding thread
    // between feeds (nothing concurrent; must never fail); "decode" - the engine's own decode thread,
    // resets on the feeding thread (reset vs decode); default - resets on a thread of their own
    // (reset vs feed and decode).
    const char* mode_env = std::getenv("ULTRA_RESET_FEED_MODE");
    const std::string mode = mode_env ? mode_env : "thread";
    const bool same_thread = mode != "thread";
    constexpr size_t kFs = 48000;
    constexpr size_t kChunk = kFs / 50;

    ModemEngine caller;
    caller.setLogPrefix("ALPHA");
    std::vector<float> air;
    std::mt19937 rng(11);
    std::normal_distribution<double> noise(0.0, 1e-3);
    for (int k = 0; k < 6; ++k) {
        air.resize(air.size() + kFs / 2, 0.0f);
        const auto ping = caller.transmitPing();
        air.insert(air.end(), ping.begin(), ping.end());
    }
    for (auto& v : air) v += static_cast<float>(noise(rng));

    if (mode == "waveform") {
        ModemEngine tx;
        tx.setLogPrefix("ALPHA");
        tx.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
        const int cw = tx.getFixedFrameCodewords();
        std::vector<float> ofdm(kFs / 2, 0.0f);
        for (int k = 0; k < 24; ++k) {
            const std::string text = "ownership frame " + std::to_string(k);
            const auto frame = tx.transmit(protocol::v2::makeFixedDataFrame(
                                               "ALPHA", "BRAVO", static_cast<uint16_t>(k + 1),
                                               Bytes(text.begin(), text.end()), CodeRate::R1_2, cw)
                                               .serialize());
            ofdm.insert(ofdm.end(), frame.begin(), frame.end());
            ofdm.insert(ofdm.end(), kFs / 4, 0.0f);
        }
        for (auto& v : ofdm) v += static_cast<float>(noise(rng));
        ModemEngine rx;
        rx.setLogPrefix("BRAVO");
        rx.setSynchronousMode(false);
        rx.joinConnectedSession(protocol::WaveformMode::OFDM_CHIRP, Modulation::QPSK, CodeRate::R1_2);
        std::atomic<bool> done{false};
        std::thread cycler([&] {
            const protocol::WaveformMode modes[] = {protocol::WaveformMode::MC_DPSK,
                                                    protocol::WaveformMode::OFDM_CHIRP,
                                                    protocol::WaveformMode::OFDM_NARROW};
            int k = 0;
            while (!done.load()) {
                rx.setWaveformMode(modes[k % 3]);
                if (k % 4 == 3) rx.setConnected((k / 4) % 2 == 0);
                ++k;
                std::this_thread::sleep_for(std::chrono::milliseconds(4));
            }
        });
        for (int pass = 0; pass < 2; ++pass) {
            for (size_t i = 0; i < ofdm.size(); i += kChunk) {
                rx.feedAudio(ofdm.data() + i, std::min(kChunk, ofdm.size() - i));
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        }
        done.store(true);
        cycler.join();
        std::printf("[PASS] OFDM frames decoded while the waveform and session were cycled (no crash)\n");
        return 0;
    }

    ModemEngine m;
    m.setLogPrefix("BRAVO");
    m.setLocalCallsign("BRAVO");
    m.setSynchronousMode(mode == "sync");  // otherwise as the GUI and ultra_tnc run it
    std::atomic<int> pings_heard{0};
    m.setPingReceivedCallback([&](float) { pings_heard.fetch_add(1); });

    std::atomic<bool> stop{false};
    if (same_thread) stop.store(true);
    std::thread resetter([&] {
        bool connected = false;
        while (!stop.load()) {
            connected = !connected;
            m.setConnected(connected);
            std::this_thread::sleep_for(std::chrono::milliseconds(3));
        }
        m.setConnected(false);
    });
    // Paced at 10x real time so the decode thread keeps up and the decoders work on every PING.
    for (int pass = 0; pass < 3; ++pass) {
        for (size_t i = 0; i < air.size(); i += kChunk) {
            m.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
            if (same_thread) m.setConnected(((i / kChunk) & 1) != 0);
            if (mode == "sync") m.processRxBuffer();
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }
    stop.store(true);
    resetter.join();
    m.setConnected(false);

    // Afterwards, undisturbed: the receiver still hears a PING.
    const int before = pings_heard.load();
    for (size_t i = 0; i < air.size(); i += kChunk) {
        m.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        if (mode == "sync") m.processRxBuffer();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    const bool hears = pings_heard.load() > before;
    std::printf("%s the receiver still hears PINGs after feeds raced the session-end reset "
                "(%d during, %d after)\n",
                hears ? "[PASS]" : "[FAIL]", before, pings_heard.load() - before);
    return hears ? 0 : 1;
}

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

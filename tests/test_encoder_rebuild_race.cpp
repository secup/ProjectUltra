// Audit 2026-12-08 (threading): ModemEngine::applyControlBandwidth rebuilds the encoder's control
// waveform (StreamingEncoder::setNarrowbandControl) under control_bandwidth_mutex_ only, while
// another thread can be encoding a PING with it (transmitPing -> encodePing). The decode thread
// rebuilds on a heard chirp of the other bandwidth (setCallNarrowband), the UI thread on an expert
// setting (setNarrowbandControl); the protocol tick keys PINGs. Two threads doing both must never
// use a freed waveform: every PING comes out at one of the two geometries' lengths. Run it under a
// sanitizer for a deterministic report (-fsanitize=thread on Linux/macOS; /fsanitize=address on
// MSVC reports a heap-use-after-free when the interleaving hits).

#include "gui/modem/modem_engine.hpp"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <set>
#include <thread>
#include <vector>

using namespace ultra;
using namespace ultra::gui;

int main() {
    ModemEngine modem;
    modem.setLogPrefix("RACE");
    modem.setNarrowbandControl(false);
    const size_t wide = modem.transmitPing().size();
    modem.setNarrowbandControl(true);
    const size_t narrow = modem.transmitPing().size();
    modem.setNarrowbandControl(false);
    std::printf("PING lengths: wideband %zu, narrowband %zu\n", wide, narrow);

    constexpr int kIterations = 200;
    std::atomic<bool> stop{false};
    std::atomic<int> bad{0};
    std::thread keyer([&] {
        for (int i = 0; i < kIterations; ++i) {
            const size_t n = modem.transmitPing().size();
            if (n != wide && n != narrow) bad.fetch_add(1);
        }
        stop.store(true);
    });
    std::thread operator_thread([&] {
        int i = 0;
        // A short pause between rebuilds: the keyer's own setCallNarrowband needs the same mutex,
        // and a tight loop of forced rebuilds would starve it rather than race it.
        while (!stop.load()) {
            modem.setNarrowbandControl((++i & 1) != 0);
            std::this_thread::sleep_for(std::chrono::microseconds(200));
        }
    });
    keyer.join();
    operator_thread.join();
    std::printf("%s PINGs at a geometry's length while the control waveform is rebuilt (%d bad)\n",
                bad.load() == 0 ? "[PASS]" : "[FAIL]", bad.load());
    return bad.load() == 0 ? 0 : 1;
}

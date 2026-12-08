// Audit 2026-12-08 (threading): ModemEngine::applyControlBandwidth rebuilds the encoder's control
// waveform (StreamingEncoder::setNarrowbandControl) under control_bandwidth_mutex_ only, while
// another thread can be encoding a PING with it (transmitPing -> encodePing). The decode thread
// rebuilds on a heard chirp of the other bandwidth (setCallNarrowband), the UI thread on an expert
// setting (setNarrowbandControl); the protocol tick keys PINGs. Two threads doing both must never
// use a freed waveform: every PING / PONG comes out at one of the two geometries' lengths. Run it under a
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
    std::setvbuf(stdout, nullptr, _IONBF, 0);  // a crash must not lose what was printed
    ModemEngine modem;
    modem.setLogPrefix("RACE");
    modem.setNarrowbandControl(false);
    const size_t wide = modem.transmitPing().size();
    modem.setNarrowbandControl(true);
    const size_t narrow = modem.transmitPing().size();
    modem.setNarrowbandControl(false);
    std::printf("PING lengths: wideband %zu, narrowband %zu\n", wide, narrow);

    // Two keying paths. transmitPing first runs setCallNarrowband, which takes control_bandwidth_mutex_
    // right before the encode: the rebuild and the read are ordered through that mutex almost always.
    // transmitPong (StationCore's PONG, keyed on the decode thread) takes no lock before encodePing:
    // nothing orders its read of control_waveform_ against a rebuild on another thread.
    constexpr int kIterations = 200;
    int bad_total = 0;
    for (const bool pong : {false, true}) {
        std::atomic<bool> stop{false};
        std::atomic<int> bad{0};
        std::thread keyer([&] {
            for (int i = 0; i < kIterations; ++i) {
                const size_t n = (pong ? modem.transmitPong() : modem.transmitPing()).size();
                if (n != wide && n != narrow) bad.fetch_add(1);
            }
            stop.store(true);
        });
        std::thread operator_thread([&] {
            int i = 0;
            // A short pause between rebuilds: transmitPing's own setCallNarrowband needs the same
            // mutex, and a tight loop of forced rebuilds would starve it rather than race it.
            while (!stop.load()) {
                modem.setNarrowbandControl((++i & 1) != 0);
                std::this_thread::sleep_for(std::chrono::microseconds(200));
            }
        });
        keyer.join();
        operator_thread.join();
        std::printf("%s %s keyed while the control waveform is rebuilt: every one at a geometry's "
                    "length (%d bad)\n",
                    bad.load() == 0 ? "[PASS]" : "[FAIL]", pong ? "PONGs" : "PINGs", bad.load());
        bad_total += bad.load();
        modem.setNarrowbandControl(false);
    }
    return bad_total == 0 ? 0 : 1;
}

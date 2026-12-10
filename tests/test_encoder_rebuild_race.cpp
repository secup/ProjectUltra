// Audit 2026-12-08 (threading): ModemEngine::applyControlBandwidth rebuilds the encoder's control
// waveform (StreamingEncoder::setNarrowbandControl) while another thread can be encoding a handshake
// frame with it. The decode thread rebuilds on a heard chirp of the other bandwidth
// (setCallNarrowband) and answers the call there (the CONNECT_ACK, keyed on the decode thread through
// StationCore), the UI thread on an expert setting (setNarrowbandControl). Two threads doing both must
// never use a freed waveform: every frame comes out at one of the two geometries' lengths. Run it
// under a sanitizer for a deterministic report (-fsanitize=thread on Linux/macOS; /fsanitize=address
// on MSVC reports a heap-use-after-free when the interleaving hits). (Until 2026-12-10 it keyed PINGs
// and PONGs, the frames that opened a call then.)

#include "gui/modem/modem_engine.hpp"
#include "protocol/frame_v2.hpp"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <thread>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);  // a crash must not lose what was printed
    const Bytes ack = v2::ConnectFrame::makeConnectAck(
                          "BRAVO", "ALPHA", static_cast<uint8_t>(protocol::WaveformMode::OFDM_CHIRP),
                          Modulation::QPSK, CodeRate::R1_2, 20.0f, 0.1f, 4)
                          .serialize();
    ModemEngine modem;
    modem.setLogPrefix("RACE");
    modem.setNarrowbandControl(false);
    const size_t wide = modem.transmit(ack).size();
    modem.setNarrowbandControl(true);
    const size_t narrow = modem.transmit(ack).size();
    modem.setNarrowbandControl(false);
    std::printf("CONNECT_ACK lengths: wideband %zu, narrowband %zu\n", wide, narrow);

    // 200 keyings, or as many as 20 s allow (at least 3). The race needs keying time overlapping the
    // rebuilds (one every 200 us), not a count: a CONNECT_ACK is ~60 ms to encode and peak-limit in a
    // release build (200 in ~12 s) and ~8 s under ASan, where 200 ran past the 1200 s guard (CI
    // 2026-12-10); 20 s of keying overlaps at least as many rebuilds there.
    constexpr int kIterations = 200;
    constexpr int kMinIterations = 3;
    constexpr auto kBudget = std::chrono::seconds(20);
    std::atomic<bool> stop{false};
    std::atomic<int> bad{0};
    int keyed = 0;
    std::thread keyer([&] {
        const auto start = std::chrono::steady_clock::now();
        for (int i = 0; i < kIterations; ++i) {
            if (i >= kMinIterations && std::chrono::steady_clock::now() - start > kBudget) break;
            const size_t n = modem.transmit(ack).size();
            if (n != wide && n != narrow) bad.fetch_add(1);
            ++keyed;
        }
        stop.store(true);
    });
    std::thread operator_thread([&] {
        int i = 0;
        // A short pause between rebuilds: a tight loop of forced rebuilds would starve the keyer's
        // lock rather than race it.
        while (!stop.load()) {
            modem.setNarrowbandControl((++i & 1) != 0);
            std::this_thread::sleep_for(std::chrono::microseconds(200));
        }
    });
    keyer.join();
    operator_thread.join();
    std::printf("%s %d CONNECT_ACKs keyed while the control waveform is rebuilt: every one at a "
                "geometry's length (%d bad)\n",
                bad.load() == 0 ? "[PASS]" : "[FAIL]", keyed, bad.load());
    return bad.load() == 0 ? 0 : 1;
}

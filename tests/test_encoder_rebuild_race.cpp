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

    constexpr int kIterations = 200;
    std::atomic<bool> stop{false};
    std::atomic<int> bad{0};
    std::thread keyer([&] {
        for (int i = 0; i < kIterations; ++i) {
            const size_t n = modem.transmit(ack).size();
            if (n != wide && n != narrow) bad.fetch_add(1);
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
    std::printf("%s CONNECT_ACKs keyed while the control waveform is rebuilt: every one at a geometry's "
                "length (%d bad)\n",
                bad.load() == 0 ? "[PASS]" : "[FAIL]", bad.load());
    return bad.load() == 0 ? 0 : 1;
}

// INV-RX-SHUTDOWN-001 (BUG-RX-SINK-SHUTDOWN-UAF): a station shutting down while its receiver delivers
// a frame. The GUI (app.hpp) and the TNC (ultra_tnc.cpp) declare ModemEngine before StationCore (and
// the GUI before its ProtocolEngine), so StationCore - whose hooks the receiver's dispatcher calls - is
// destroyed first, and until 2026-12-12 the receive threads stopped only in ~ModemEngine, after it: a
// delivery in flight, or the next one, ran on a dead StationCore (its tone-ACK staircase) and, in the
// GUI, a dead ProtocolEngine. Now ~StationCore ends the receiver first (ModemEngine::stopReceiving):
// when StationCore's destructor returns, no delivery runs and none will.
//
// The station hears a CONNECT on its asynchronous receiver; the frontend's before-RX hook sleeps
// inside the delivery while the StationCore is destroyed. The hook must have returned before the
// destructor did, and never run again. Then the protocol, which outlives the station, is driven:
// ~StationCore cleared every hook that captured it.

#include "gui/modem/modem_engine.hpp"
#include "gui/modem/station_core.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/protocol_engine.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>
#include <thread>
#include <vector>

using namespace ultra;
using namespace ultra::gui;
namespace v2 = ultra::protocol::v2;
using protocol::WaveformMode;

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what);
    if (!ok) ++failures;
}

constexpr size_t kFs = 48000;
constexpr size_t kChunk = 960;

std::vector<float> onAir(const std::vector<float>& burst, double snr_db, uint32_t seed) {
    double p = 0.0;
    for (float s : burst) p += double(s) * s;
    p /= double(std::max<size_t>(1, burst.size()));
    const double sigma = std::sqrt(p / std::pow(10.0, snr_db / 10.0) / (3000.0 / (kFs / 2.0)));
    std::vector<float> air(kFs / 2, 0.0f);
    air.insert(air.end(), burst.begin(), burst.end());
    air.resize(air.size() + 3 * kFs, 0.0f);
    std::mt19937 rng(seed);
    std::normal_distribution<double> noise(0.0, sigma);
    for (auto& v : air) v += static_cast<float>(noise(rng));
    return air;
}

}  // namespace

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    ModemEngine caller;
    caller.setLogPrefix("ALPHA");
    const auto connect = v2::ConnectFrame::makeConnect(
        "ALPHA", "BRAVO", protocol::ModeCapabilities::ALL | protocol::ModeCapabilities::PHY_MASK_V1,
        static_cast<uint8_t>(WaveformMode::AUTO));
    const auto air = onAir(caller.transmit(connect.serialize()), 20.0, 7);

    // The GUI's declaration order: the modem first, then the protocol, then the station.
    ModemEngine m;
    m.setLogPrefix("BRAVO");
    m.setLocalCallsign("BRAVO");
    protocol::ConnectionConfig cfg;
    protocol::ProtocolEngine p(cfg);
    p.setLocalCallsign("BRAVO");

    std::atomic<int> entered{0};
    std::atomic<int> returned_after_destruction{0};
    std::atomic<int> entered_after_destruction{0};
    std::atomic<bool> station_gone{false};
    {
        StationCore core(m, p);
        StationFrontend fe;
        fe.queue_tx = [](const std::vector<float>&, const char*, bool, bool) { return true; };
        fe.tx_active = [] { return false; };
        ModemProtocolFrontendHooks hooks;
        hooks.before_rx_data = [&](const Bytes&, float, float, SNRSource, bool, float) {
            if (station_gone.load()) entered_after_destruction.fetch_add(1);
            entered.fetch_add(1);
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            if (station_gone.load()) returned_after_destruction.fetch_add(1);
        };
        core.install(std::move(fe), std::move(hooks));

        // Asynchronous receive (the GUI's): the decode thread decodes, the dispatcher delivers. Fed at
        // the sound card's pace (20 ms per 20 ms chunk): faster, the real-time receiver load-sheds.
        std::thread feeder([&] {
            auto next = std::chrono::steady_clock::now();
            for (size_t i = 0; i < air.size() && entered.load() == 0; i += kChunk) {
                m.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
                next += std::chrono::milliseconds(20);
                std::this_thread::sleep_until(next);
            }
        });
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
        while (entered.load() == 0 && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        feeder.join();
        check(entered.load() > 0, "the receiver delivers the CONNECT to the station's hook");
        // The hook is now sleeping inside the delivery: the station goes away under it.
    }
    station_gone.store(true);
    // A delivery the destructor did not wait for wakes up now and sees the station gone.
    std::this_thread::sleep_for(std::chrono::milliseconds(800));
    for (size_t i = 0; i < air.size(); i += kChunk) {  // more audio, at pace: no delivery
        m.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    std::printf("hook entered %d time(s); returned after the station died %d, entered after %d\n",
                entered.load(), returned_after_destruction.load(), entered_after_destruction.load());
    check(returned_after_destruction.load() == 0,
          "the delivery in flight finished before StationCore's destructor returned");
    check(entered_after_destruction.load() == 0, "no delivery reaches a destroyed station");
    // The protocol outlives its station here: driven now, it must find no callback into the dead
    // station (until 2026-12-12 an abort ran onConnectionChanged on it). The CONNECT the station
    // took left the protocol mid-handshake, so an abort and timers have callbacks to fire.
    std::printf("protocol state after the station died: %d\n", static_cast<int>(p.getState()));
    p.abort();
    for (int i = 0; i < 200; ++i) p.tick(50);
    p.connect("ALPHA");
    for (int i = 0; i < 400; ++i) p.tick(50);
    p.abort();
    check(true, "the protocol runs (abort, connect, 30 s of ticks) after its station died");
    return failures == 0 ? 0 : 1;
}

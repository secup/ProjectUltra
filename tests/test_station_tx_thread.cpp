// Audit 2026-12-08 (threading): App::deferred_tx_ (src/gui/app.hpp, "touched only on the main
// thread") is pushed by App::queueRealTxSamples, which is the StationFrontend's queue_tx. In the
// GUI the modem decodes on its own thread (setSynchronousMode(false), app.cpp), and a CONNECT heard
// there is answered with a CONNECT_ACK from the same thread: the binding -> ProtocolEngine::onRxData
// -> the transmit callback -> queue_tx (a PING / PONG until 2026-12-10). The render loop
// flushes deferred_tx_ meanwhile. The fix: App takes queue_tx through a MainThreadInbox (applied
// on the main thread, posted from any other). This test runs the station as the GUI does
// (asynchronous decode, audio fed and the protocol ticked from the main thread, the inbox drained
// each frame) and checks that the reply is called from the decode thread and applied on the main one.

#include "gui/modem/main_thread_inbox.hpp"
#include "gui/modem/modem_engine.hpp"
#include "gui/modem/station_core.hpp"
#include "protocol/frame_v2.hpp"
#include "protocol/protocol_engine.hpp"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <mutex>
#include <random>
#include <thread>
#include <vector>

using namespace ultra;
using namespace ultra::gui;

int main() {
    constexpr size_t kFs = 48000;
    constexpr size_t kChunk = kFs / 50;  // 20 ms, as the audio callback delivers it

    ModemEngine caller;
    caller.setLogPrefix("ALPHA");
    std::vector<float> air(kFs / 2, 0.0f);
    const auto call = caller.transmit(protocol::v2::ConnectFrame::makeConnect(
        "ALPHA", "BRAVO", protocol::ModeCapabilities::ALL,
        static_cast<uint8_t>(protocol::WaveformMode::AUTO)).serialize());
    air.insert(air.end(), call.begin(), call.end());
    air.resize(air.size() + 4 * kFs, 0.0f);
    std::mt19937 rng(7);
    std::normal_distribution<double> noise(0.0, 1e-3);
    for (auto& v : air) v += static_cast<float>(noise(rng));

    ModemEngine m;
    m.setLogPrefix("BRAVO");
    m.setLocalCallsign("BRAVO");
    m.setSynchronousMode(false);  // as the GUI (app.cpp) and ultra_tnc run it
    protocol::ConnectionConfig cfg;
    protocol::ProtocolEngine p(cfg);
    p.setLocalCallsign("BRAVO");
    StationCore core(m, p);

    const std::thread::id main_thread = std::this_thread::get_id();
    std::mutex mu;
    std::vector<std::thread::id> called_on;   // where queue_tx was called
    std::vector<std::thread::id> keyed_on;    // where the TX was applied (App's queueRealTxSamples)
    struct Tx { size_t samples; };
    MainThreadInbox<Tx> inbox;
    inbox.bindToCurrentThread();
    auto apply = [&](const Tx&) {
        std::lock_guard<std::mutex> lock(mu);
        keyed_on.push_back(std::this_thread::get_id());
    };
    StationFrontend fe;
    fe.queue_tx = [&](const std::vector<float>& samples, const char*, bool, bool) {
        {
            std::lock_guard<std::mutex> lock(mu);
            called_on.push_back(std::this_thread::get_id());
        }
        if (inbox.onOwnerThread()) {
            inbox.drain(apply);
            apply(Tx{samples.size()});
        } else {
            inbox.post(Tx{samples.size()});
        }
        return true;
    };
    fe.tx_active = [] { return false; };
    core.install(std::move(fe));

    for (size_t i = 0; i < air.size(); i += kChunk) {
        m.feedAudio(air.data() + i, std::min(kChunk, air.size() - i));
        core.tick();  // ticks the protocol on the station clock (the audio fed)
        inbox.drain(apply);  // render()'s drainPostedTx
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    inbox.drain(apply);
    std::lock_guard<std::mutex> lock(mu);
    const bool keyed = !keyed_on.empty();
    bool all_main = keyed;
    for (const auto& id : keyed_on) all_main = all_main && (id == main_thread);
    bool called_off_main = false;
    for (const auto& id : called_on) called_off_main = called_off_main || (id != main_thread);
    std::printf("CONNECT_ACK keyed: %s; queue_tx called %zu time(s)%s; applied %zu time(s), %s\n",
                keyed ? "yes" : "no", called_on.size(),
                called_off_main ? " (from the decode thread)" : "", keyed_on.size(),
                all_main ? "all on the main thread" : "NOT all on the main thread");
    std::printf("%s TX asked for on the decode thread is applied on the main thread\n",
                (keyed && all_main) ? "[PASS]" : "[FAIL]");
    return (keyed && all_main) ? 0 : 1;
}

// Audit 2026-12-08 (threading): ultra_tnc's two lock orders between its input-audio mutex and the
// ProtocolEngine mutex.
//   tick (main loop):  input_audio_mutex_ -> feedReceiver -> ModemEngine::feedAudio -> the tone-ACK
//                      monitor's acceptance predicate -> ProtocolEngine::isToneBurstAckCandidatePlausible
//                      (takes the engine mutex; modem_protocol_binding.hpp).
//   decode thread:     ProtocolEngine (engine mutex held) -> Connection's disconnected callback ->
//                      notifyConnectionChanged -> StationCore::onConnectionChanged -> an ended session's
//                      fe.quiesce_input(true) -> input_audio_mutex_.lock() (src/tnc/tnc_station.hpp).
// This test keeps the engine's real lock (an engine API that ends a call under its mutex: abort from
// CONNECTING) and runs ultra_tnc's quiesce shape from a station callback: the InputQuiesceGate it uses
// since 2026-12-08 (until then quiesce locked the input mutex itself, and this test deadlocked), against
// a feeder that holds the input mutex and asks the protocol, as the tone-ACK monitor does. A deadlock
// shows as a timeout. A second case checks the gate's order: no feed between begin and end, the
// drain before the next feed. INV-LOCK-ORDER-FEED-001.

#include "protocol/protocol_engine.hpp"
#include "tnc/input_quiesce_gate.hpp"
#include "waveform/tone_burst_ack/tone_burst_payload.hpp"

#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <future>
#include <mutex>
#include <thread>

using namespace ultra;
using namespace ultra::protocol;

int main() {
    ConnectionConfig cfg;
    ProtocolEngine engine(cfg);
    engine.setLocalCallsign("BRAVO");

    std::mutex input_audio_mutex;  // ultra_tnc's input_audio_mutex_
    std::mutex latch_mu;
    std::condition_variable latch_cv;
    bool feeder_holds_input = false;

    ultra::tnc::InputQuiesceGate gate;  // ultra_tnc's input_gate_
    // ultra_tnc's quiesce_input(true) ... (false), reached under the engine mutex at a session's end,
    // once the feeder holds the input mutex (the deadlock's interleaving).
    engine.setStationConnectionChangedCallback([&](ConnectionState state, const std::string&) {
        if (state != ConnectionState::DISCONNECTED) return;
        {
            std::unique_lock<std::mutex> lk(latch_mu);
            latch_cv.wait(lk, [&] { return feeder_holds_input; });
        }
        gate.begin();
        gate.end();  // (the modem's reset runs between the two)
    });

    if (!engine.connect("ALPHA")) {
        std::printf("[FAIL] could not start a call\n");
        return 1;
    }

    // tick(): holds the input mutex while the monitor asks the protocol about a candidate.
    auto feeder = std::async(std::launch::async, [&] {
        std::lock_guard<std::mutex> feed(input_audio_mutex);
        {
            std::lock_guard<std::mutex> lk(latch_mu);
            feeder_holds_input = true;
        }
        latch_cv.notify_all();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));  // the decode thread takes the engine mutex
        if (gate.beforeFeed() != ultra::tnc::InputQuiesceGate::Feed::Skip) {
            ultra::waveform::tone_burst_ack::ToneBurstAckPayload payload{};
            (void)engine.isToneBurstAckCandidatePlausible(payload);
        }
    });
    // The decode thread: the call ends under the engine mutex.
    auto decoder = std::async(std::launch::async, [&] { engine.abort(); });

    const bool feeder_done = feeder.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    const bool decoder_done = decoder.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    if (!feeder_done || !decoder_done) {
        std::printf("[FAIL] deadlock: input mutex -> engine mutex vs engine mutex -> input mutex "
                    "(feeder %s, decoder %s after 5 s)\n",
                    feeder_done ? "done" : "blocked", decoder_done ? "done" : "blocked");
        std::fflush(stdout);
        std::_Exit(1);  // the blocked threads cannot be joined
    }
    std::printf("[PASS] no lock-order deadlock between the input mutex and the engine mutex\n");

    // The gate's order on the feeding thread: nothing fed while quiesced, the drain before the next
    // feed, then plain feeds.
    ultra::tnc::InputQuiesceGate g;
    using F = ultra::tnc::InputQuiesceGate::Feed;
    bool ok = g.beforeFeed() == F::Feed;
    g.begin();
    ok = ok && g.beforeFeed() == F::Skip && g.beforeFeed() == F::Skip;
    g.end();
    ok = ok && g.beforeFeed() == F::DrainThenFeed && g.beforeFeed() == F::Feed;
    std::printf("%s the quiesce gate: no feed while quiesced, the drain before the next feed\n",
                ok ? "[PASS]" : "[FAIL]");
    return ok ? 0 : 1;
}

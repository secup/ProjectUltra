// Audit 2026-12-08 (threading): ultra_tnc's two lock orders between its input-audio mutex and the
// ProtocolEngine mutex.
//   tick (main loop):  input_audio_mutex_ -> feedReceiver -> ModemEngine::feedAudio -> the tone-ACK
//                      monitor's acceptance predicate -> ProtocolEngine::isToneBurstAckCandidatePlausible
//                      (takes the engine mutex; modem_protocol_binding.hpp).
//   decode thread:     ProtocolEngine (engine mutex held) -> Connection's disconnected callback ->
//                      notifyConnectionChanged -> StationCore::onConnectionChanged -> an ended session's
//                      fe.quiesce_input(true) -> input_audio_mutex_.lock() (tools/ultra_tnc.cpp).
// This test keeps the engine's real lock (an engine API that ends a call under its mutex: abort from
// PROBING) and stands in for StationCore + ultra_tnc's quiesce with a station callback that locks the
// same kind of input mutex, then runs both orders on two threads. A deadlock shows as a timeout.

#include "protocol/protocol_engine.hpp"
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

    // ultra_tnc's quiesce_input(true), reached under the engine mutex at a session's end.
    engine.setStationConnectionChangedCallback([&](ConnectionState state, const std::string&) {
        if (state != ConnectionState::DISCONNECTED) return;
        {
            std::unique_lock<std::mutex> lk(latch_mu);
            latch_cv.wait(lk, [&] { return feeder_holds_input; });
        }
        std::lock_guard<std::mutex> quiesce(input_audio_mutex);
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
        ultra::waveform::tone_burst_ack::ToneBurstAckPayload payload{};
        (void)engine.isToneBurstAckCandidatePlausible(payload);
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
    return 0;
}

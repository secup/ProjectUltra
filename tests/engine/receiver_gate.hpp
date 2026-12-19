#pragma once

// Test-only access to a fresh station's loops and decoded call input.

#include <atomic>
#include <chrono>
#include <thread>

#include "base/sample_time.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "session/call_control.hpp"

namespace ultra::engine {

struct ReceiverGate {
    static session::CallControl& startSession(StationCore& core, SampleTime period) {
        auto& s = *core.impl_;
        s.startSession(period);
        return *s.calls;
    }

    // Control runs normally. The receiver either stays off or waits for the first queued
    // period before its simulated preemption.
    static void startControl(StationCore& core) {
        auto& s = *core.impl_;
        s.control_thread = std::thread([&s] { s.controlLoop(); });
    }

    static void delayReceiver(StationCore& core, std::chrono::duration<double> delay) {
        auto& s = *core.impl_;
        s.receiver_thread = std::thread([&s, delay] {
            s.rx_wake.wait(0, std::memory_order_acquire);
            std::this_thread::sleep_for(delay);
            s.receiverLoop();
        });
    }
};

}  // namespace ultra::engine

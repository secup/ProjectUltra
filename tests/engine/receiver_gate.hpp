#pragma once

// Test-only access to a fresh station's loops and decoded call input.

#include <atomic>
#include <chrono>
#include <cstddef>
#include <deque>
#include <limits>
#include <optional>
#include <thread>
#include <utility>
#include <vector>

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

    // Taking the ConnectAck publishes the answerer's setup before the ACK goes on air.
    static bool answer(StationCore& core, const session::Heard& request, SampleTime from) {
        auto& s = *core.impl_;
        s.noteControlCfo(
            {request.band, request.start, 0.0, std::numeric_limits<double>::quiet_NaN()});
        s.calls->heard(request);
        if (!s.calls->takeJob()) return false;
        s.installSetups(from);
        return s.data_rx != nullptr;
    }

    // One period of control and card, the receiver's word being whether a frame is heard; whether
    // the card keys.
    static bool stepControl(StationCore& core, SampleTime at, SampleTime period, bool receiving) {
        auto& s = *core.impl_;
        RxItem progress{};
        progress.decided_through = at;
        progress.at = at + period;
        progress.receiving = receiving;
        s.controlStep({&progress, 1}, at + period, at + period);
        std::vector<float> played(static_cast<std::size_t>(period));
        return s.playout.period(at, played);
    }

    static void deliver(StationCore& core, const rx::RxEvent& event, SampleTime at) {
        core.impl_->deliver(event, at);
    }

    // Inline's queue: `item` of the push ending at `end` goes in; what control may see by `by`,
    // out.
    static void hold(StationCore& core, RxItem item, SampleTime end) {
        core.impl_->hold(std::move(item), end);
    }
    static std::vector<RxItem> release(StationCore& core, SampleTime by) {
        std::vector<RxItem> out;
        for (std::deque<RxItem>& held = core.impl_->held; !held.empty() && held.front().at <= by;
             held.pop_front())
            out.push_back(std::move(held.front()));
        return out;
    }

    // Queues the call's first ACK once more, due `later`: a second answer to one burst. Gives its
    // not_before.
    static std::optional<SampleTime> answerAgain(StationCore& core, SampleTime later) {
        auto& s = *core.impl_;
        if (!s.first_burst_ack) return std::nullopt;
        AckJob again = *s.first_burst_ack;
        again.not_before += later;
        s.acks_due.push_back(again);
        return again.not_before;
    }

    // Control runs normally. The receiver either stays off or waits for the first queued
    // period before its simulated preemption.
    static void startControl(StationCore& core) {
        auto& s = *core.impl_;
        s.control_thread = std::thread([&s] { s.controlLoop(); });
    }

    static void emit(StationCore& core, StationEvent event) {
        core.impl_->events_out.emit(std::move(event));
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

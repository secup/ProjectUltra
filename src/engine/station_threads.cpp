// StationCore on a real sound card (docs/design/engine.md, Threads): the callback only masks and
// moves samples and runs the playout; a receiver thread and a control thread do the rest. Every
// hand-off is an audio::SpscQueue, and a thread with nothing to do waits on an atomic counter -
// no lock, no clock.

#include <atomic>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <span>
#include <stop_token>
#include <thread>
#include <utility>
#include <vector>

#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"

namespace ultra::engine {

namespace {

constexpr std::size_t kReceiverChunk = 4800;  // the most the receiver takes per push: 100 ms

// Wakes every thread waiting on `counter`.
void bump(std::atomic<std::uint64_t>& counter) {
    counter.fetch_add(1, std::memory_order_release);
    counter.notify_all();
}

}  // namespace

void StationCore::Impl::wakeControl() {
    bump(wake);
}

// The audio callback: never allocates, locks or waits.
bool StationCore::Impl::periodThreads(std::span<const float> heard, std::span<float> played) {
    SampleTime expected = 0;
    (void)first_period.compare_exchange_strong(expected, static_cast<SampleTime>(heard.size()));
    const SampleTime start = card_now.load(std::memory_order_relaxed);
    for (std::size_t i = 0; i < heard.size(); ++i) {
        // A half-duplex radio hears nothing from its key until it hears again (air time).
        float sample = playout.deaf(airOf(start + static_cast<SampleTime>(i))) ? 0.0F : heard[i];
        if (!heard_ring.tryPush(std::move(sample))) dropped.fetch_add(1, std::memory_order_relaxed);
    }
    heard_written.fetch_add(heard.size(), std::memory_order_release);
    heard_written.notify_all();
    const bool ptt = playout.period(start, played);
    card_now.store(start + static_cast<SampleTime>(heard.size()), std::memory_order_release);
    wakeControl();
    return ptt;
}

void StationCore::Impl::receiverLoop(const std::stop_token& stop) {
    std::vector<float> chunk(kReceiverChunk);
    std::vector<rx::RxEvent> found;
    SampleTime consumed = 0;  // the stream position of the next sample
    std::uint64_t seen = 0;
    const auto hand = [this, &stop](RxItem&& item) {
        while (!rx_out.tryPush(std::move(item)) && !stop.stop_requested())
            std::this_thread::yield();  // control drains it every step
    };
    while (!stop.stop_requested()) {
        heard_written.wait(seen, std::memory_order_acquire);
        seen = heard_written.load(std::memory_order_acquire);
        while (const std::size_t n = heard_ring.popSome(chunk)) {
            AcceptanceRequest request;
            while (acceptance_out.tryPop(request))
                receiver.setAcceptance(acceptanceFor(request.kind, me, request.peer), consumed);
            found.clear();
            receiver.push(std::span(chunk).first(n), found);
            consumed += static_cast<SampleTime>(n);
            for (rx::RxEvent& event : found)
                hand(RxItem{std::move(event), 0, 0});
            hand(RxItem{std::nullopt, airOf(receiver.decidedThrough()), 0});
            heard_consumed.fetch_add(n, std::memory_order_release);
            wakeControl();
        }
    }
}

// One step on whatever has arrived. Control sees a frame when the receiver has decoded it: the
// latency is real, not modelled. A job is handed to Playout up to two periods before it keys, the
// most this thread may lag the callback.
void StationCore::Impl::controlThreaded() {
    if (!calls) {
        const SampleTime period = first_period.load(std::memory_order_acquire);
        if (period == 0) return;
        startSession(period);
    }
    const SampleTime card = card_now.load(std::memory_order_acquire);
    items.clear();
    RxItem item;
    while (rx_out.tryPop(item)) {
        item.at = card;
        items.push_back(std::move(item));
    }
    controlStep(items, card, card + 2 * period_size);
}

void StationCore::Impl::controlLoop(const std::stop_token& stop) {
    std::uint64_t seen = 0;
    while (!stop.stop_requested()) {
        wake.wait(seen, std::memory_order_acquire);
        seen = wake.load(std::memory_order_acquire);
        controlThreaded();
        wake_done.store(seen, std::memory_order_release);
    }
}

bool StationCore::Impl::caughtUp() const {
    const std::uint64_t wanted = wake.load(std::memory_order_acquire);
    return heard_consumed.load(std::memory_order_acquire) ==
               heard_written.load(std::memory_order_acquire) &&
           rx_out.size() == 0 && wake_done.load(std::memory_order_acquire) == wanted;
}

void StationCore::start() {
    Impl& s = *impl_;
    if (s.settings.threading != Threading::Threads || s.control_thread.joinable()) return;
    s.receiver_thread = std::jthread([&s](const std::stop_token& stop) { s.receiverLoop(stop); });
    s.control_thread = std::jthread([&s](const std::stop_token& stop) { s.controlLoop(stop); });
}

void StationCore::stop() {
    Impl& s = *impl_;
    if (!s.control_thread.joinable()) return;
    s.receiver_thread.request_stop();
    s.control_thread.request_stop();
    bump(s.heard_written);
    bump(s.wake);
    s.receiver_thread.join();
    s.control_thread.join();
}

}  // namespace ultra::engine

// StationCore on a real sound card (docs/design/engine.md, Threads): the callback only masks and
// moves samples and runs the playout; a receiver thread and a control thread do the rest. Every
// hand-off is an audio::SpscQueue, and a thread with nothing to do waits on an atomic counter -
// no lock, no clock.

#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <span>
#include <thread>
#include <utility>
#include <vector>

#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"

namespace ultra::engine {

namespace {

constexpr std::size_t kReceiverChunk = 4800;  // the most the receiver takes per push: 100 ms
constexpr std::size_t kMaskBlock = 256;       // the callback masks and queues this many at once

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
    assert(static_cast<SampleTime>(heard.size()) == first_period.load(std::memory_order_relaxed));
    const SampleTime start = card_now.load(std::memory_order_relaxed);
    // A half-duplex radio hears nothing from its key until it hears again (air time).
    std::array<float, kMaskBlock> block{};
    std::size_t queued = 0;
    for (std::size_t from = 0; from < heard.size() && !overflowed; from += kMaskBlock) {
        const std::size_t n = std::min(kMaskBlock, heard.size() - from);
        for (std::size_t i = 0; i < n; ++i) {
            const SampleTime at = start + static_cast<SampleTime>(from + i);
            block[i] = playout.deaf(airOf(at)) ? 0.0F : heard[from + i];
        }
        const std::size_t pushed = heard_ring.pushSome(std::span<const float>(block.data(), n));
        queued += pushed;
        overflowed = pushed < n;
    }
    dropped.fetch_add(heard.size() - queued, std::memory_order_relaxed);
    heard_written.fetch_add(static_cast<SampleTime>(queued), std::memory_order_release);
    bump(rx_wake);
    const bool ptt = playout.period(start, played);
    card_now.store(start + static_cast<SampleTime>(heard.size()), std::memory_order_release);
    wakeControl();
    return ptt;
}

void StationCore::Impl::receiverLoop() {
    std::vector<float> chunk(kReceiverChunk);
    std::vector<rx::RxEvent> found;
    std::vector<rx::AckEvent> found_acks;
    std::uint64_t seen = 0;
    // The receiver alone pushes, so room only grows while it waits; control drains every step.
    const auto hand = [this](RxItem&& item) {
        while (rx_out.size() == rx_out.capacity() && !stopping.load(std::memory_order_acquire))
            std::this_thread::yield();
        (void)rx_out.tryPush(std::move(item));
    };
    while (!stopping.load(std::memory_order_acquire)) {
        rx_wake.wait(seen, std::memory_order_acquire);
        seen = rx_wake.load(std::memory_order_acquire);
        while (const std::size_t n = heard_ring.popSome(chunk)) {
            ReceiverRequest request;
            while (requests_out.tryPop(request))
                if (std::optional<RxItem> miss = receiverApply(request)) hand(std::move(*miss));
            found.clear();
            receiver.push(std::span(chunk).first(n), found);
            found_acks.clear();
            acks.push(std::span(chunk).first(n), found_acks);
            rx_consumed += static_cast<SampleTime>(n);
            for (rx::RxEvent& event : found)
                hand(RxItem{std::move(event), std::nullopt, 0, 0, 0});
            for (rx::AckEvent& event : found_acks) {
                RxItem item{std::nullopt, std::move(event), 0, 0, 0};
                item.ack_turn = rx_ack_turn;
                hand(std::move(item));
            }
            RxItem progress{std::nullopt, std::nullopt, airOf(receiver.decidedThrough()), 0,
                            rx_consumed};
            // A copy, not a move: rx keeps its readings' reserved capacity across pushes so the
            // receive thread never allocates for them (test_signature_work); moving would hand it
            // away.
            progress.work = receiver.work();
            hand(std::move(progress));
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
    const std::uint64_t sent_commands = commands_sent.load(std::memory_order_acquire);
    items.clear();
    SampleTime through = control_through.load(std::memory_order_relaxed);
    RxItem item;
    while (rx_out.tryPop(item)) {
        item.at = card;
        through = std::max(through, item.consumed);
        items.push_back(std::move(item));
    }
    flushRequests();
    controlStep(items, card, card + 2 * period_size);
    readDuty(card);  // the card has played to `card`: its period ended before it was published
    // Published once the step is done: what caughtUp() compares.
    control_through.store(through, std::memory_order_release);
    jobs_left.store(jobsLeft(), std::memory_order_release);
    commands_done.store(sent_commands, std::memory_order_release);
    control_card.store(card, std::memory_order_release);
}

void StationCore::Impl::controlLoop() {
    std::uint64_t seen = 0;
    while (!stopping.load(std::memory_order_acquire)) {
        wake.wait(seen, std::memory_order_acquire);
        seen = wake.load(std::memory_order_acquire);
        controlThreaded();
    }
}

// Every sample queued so far has been through the receiver and its results through a finished
// control step, which also saw the card's latest position and every command queued.
bool StationCore::Impl::caughtUp() const {
    return control_card.load(std::memory_order_acquire) ==
               card_now.load(std::memory_order_acquire) &&
           control_through.load(std::memory_order_acquire) ==
               heard_written.load(std::memory_order_acquire) &&
           commands_done.load(std::memory_order_acquire) ==
               commands_sent.load(std::memory_order_acquire);
}

void StationCore::start() {
    Impl& s = *impl_;
    if (s.settings.threading != Threading::Threads || s.receiver_thread.joinable() ||
        s.control_thread.joinable())
        return;
    s.stopping.store(false, std::memory_order_release);
    s.receiver_thread = std::thread([&s] { s.receiverLoop(); });
    try {
        s.control_thread = std::thread([&s] { s.controlLoop(); });
    } catch (...) {  // the system refused a thread: the receiver is stopped, never left running
        stop();
        throw;
    }
}

void StationCore::stop() {
    Impl& s = *impl_;
    if (!s.receiver_thread.joinable() && !s.control_thread.joinable()) return;
    s.stopping.store(true, std::memory_order_release);
    bump(s.rx_wake);
    bump(s.wake);
    if (s.receiver_thread.joinable()) s.receiver_thread.join();
    if (s.control_thread.joinable()) s.control_thread.join();
}

}  // namespace ultra::engine

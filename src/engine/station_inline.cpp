// Inline: receiver and control in the caller's period, what a threaded receiver takes modelled by
// the hold before control sees it (docs/design/engine.md, Threads).

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <span>
#include <utility>

#include "engine/station_impl.hpp"

namespace ultra::engine {

void StationCore::Impl::receiveInline(SampleTime at, std::span<const float> heard) {
    // A half-duplex radio hears nothing from its key until it hears again. Capture sample j left
    // the air at airOf(j); rx keeps stream positions, session and Playout read air times.
    masked.assign(heard.begin(), heard.end());
    for (std::size_t i = 0; i < masked.size(); ++i)
        if (playout.deaf(airOf(at + static_cast<SampleTime>(i)))) masked[i] = 0.0F;
    shown.noteHeard(masked);
    // Control sees them once decoded, as a threaded receiver's would come.
    const SampleTime end = at + static_cast<SampleTime>(heard.size());
    receiveStep(masked, end + settings.decode_bound);
    for (RxItem& item : step)
        hold(std::move(item), end);
}

// A robust frame's event waits until its reads have ended, everything else for the decode bound
// (engine.md, Threads). An event passes older progress, which then only understates what
// the receiver has decided, and never another event: control sees it no sooner than that one, which
// its time then says.
void StationCore::Impl::hold(RxItem&& item, SampleTime end) {
    if (item.event && item.event->read_delay > 0) item.at = end + item.event->read_delay;
    auto place = held.end();
    while (place != held.begin()) {
        const RxItem& before = *std::prev(place);
        if (before.event || before.ack) {
            item.at = std::max(item.at, before.at);
            break;
        }
        if (before.at <= item.at) break;
        --place;
    }
    held.insert(place, std::move(item));
}

bool StationCore::Impl::periodInline(std::span<const float> heard, std::span<float> played) {
    if (!calls) startSession(static_cast<SampleTime>(heard.size()));
    const SampleTime start = card_now.load(std::memory_order_relaxed);
    const SampleTime end = start + static_cast<SampleTime>(heard.size());
    receiveInline(start, heard);
    const std::uint64_t sent_commands = commands_sent.load(std::memory_order_acquire);
    items.clear();
    while (!held.empty() && held.front().at <= end) {
        items.push_back(std::move(held.front()));
        held.pop_front();
    }
    controlStep(items, end, end);
    jobs_left.store(jobsLeft(), std::memory_order_release);
    commands_done.store(sent_commands, std::memory_order_release);
    const bool ptt = playout.period(start, played);
    // The meter reads what the card has played: after the period, as under Threads.
    readDuty(end);
    card_now.store(end, std::memory_order_release);
    return ptt;
}

}  // namespace ultra::engine

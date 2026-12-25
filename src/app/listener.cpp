#include "app/listener.hpp"

#include <algorithm>
#include <utility>

namespace ultra::app {

namespace {

// Ten seconds of the card. The longest single push took 0.16 s of one M4 core.
constexpr std::size_t kQueuedSamples = 480000;

}  // namespace

Listener::Listener(engine::Threading threading, HeardQueue& shown, std::size_t period_samples,
                   std::span<const wire::Callsign> known)
    : tap_(shown, period_samples),
      queue_(kQueuedSamples / std::min<std::size_t>(period_samples, 512)) {
    monitor_.remember(known);
    names_added_ = monitor_.namesAdded();
    if (threading == engine::Threading::Threads) thread_ = std::thread([this] { run(); });
}

Listener::~Listener() {
    if (!thread_.joinable()) return;
    stop_.store(true, std::memory_order_release);
    wake_.fetch_add(1, std::memory_order_release);
    wake_.notify_all();
    thread_.join();
}

bool Listener::period(std::span<const float> heard, std::span<float> played) {
    std::ranges::fill(played, 0.0F);
    tap_.listen(heard.size(), [](std::size_t) { return true; });
    tap_.period(heard, played);
    queue(heard);
    if (!thread_.joinable()) readQueued();
    return false;
}

void Listener::queue(std::span<const float> heard) {
    SampleTime start = noted_.load(std::memory_order_relaxed);
    while (!heard.empty()) {
        Block block{};
        block.start = start;
        block.samples = std::min(block.audio.size(), heard.size());
        std::ranges::copy(heard.first(block.samples), block.audio.begin());
        heard = heard.subspan(block.samples);
        start += static_cast<SampleTime>(block.samples);
        if (queue_.pushSome(std::span<const Block>(&block, 1)) == 0)
            lost_.fetch_add(block.samples, std::memory_order_relaxed);
    }
    noted_.store(start, std::memory_order_release);
    wake_.fetch_add(1, std::memory_order_release);
    wake_.notify_all();
}

void Listener::run() {
    std::uint64_t seen = 0;
    while (!stop_.load(std::memory_order_acquire)) {
        readQueued();
        wake_.wait(seen, std::memory_order_acquire);
        seen = wake_.load(std::memory_order_acquire);
    }
}

void Listener::readQueued() {
    constexpr std::array<float, 512> kSilence{};
    Block block;
    while (!stop_.load(std::memory_order_acquire) && queue_.tryPop(block)) {
        // Behind lost blocks: silence first, for as long as they were.
        SampleTime missing = block.start - read_.load(std::memory_order_relaxed);
        while (missing > 0 && !stop_.load(std::memory_order_acquire)) {
            const auto part = std::min(kSilence.size(), static_cast<std::size_t>(missing));
            read(std::span(kSilence).first(part), false);
            missing -= static_cast<SampleTime>(part);
        }
        read(std::span(block.audio).first(block.samples), true);
    }
}

void Listener::read(std::span<const float> audio, bool received) {
    if (received)
        monitor_.push(audio, heard_);
    else
        monitor_.pushLost(audio, heard_);
    if (!heard_.empty()) tell();
    {
        const bool points = monitor_.points().take(points_);
        const std::scoped_lock lock(mutex_);
        told_.air = monitor_.air();
        told_.robust_end = monitor_.points().robustEnd();
        if (points) told_.points = points_;
    }
    read_.fetch_add(static_cast<SampleTime>(audio.size()), std::memory_order_release);
}

void Listener::tell() {
    std::vector<monitor::CallRecord> calls;
    for (const monitor::Call& call : monitor_.calls())
        if (std::ranges::any_of(
                heard_, [&call](const monitor::Heard& h) { return h.call == call.record.number; }))
            calls.push_back(call.record);
    std::vector<wire::Callsign> names;
    for (const monitor::Names::Name& name : monitor_.names())
        names.push_back(name.callsign);
    const std::scoped_lock lock(mutex_);
    std::ranges::move(heard_, std::back_inserter(told_.heard));
    std::ranges::move(calls, std::back_inserter(told_.calls));
    told_.names = std::move(names);
    const std::uint64_t before = std::exchange(names_added_, monitor_.namesAdded());
    told_.learned = told_.learned || names_added_ != before;
    heard_.clear();
}

Listener::Told Listener::look() {
    const std::scoped_lock lock(mutex_);
    Told told = std::exchange(told_, {});
    told_.air = told.air;
    told_.robust_end = told.robust_end;
    return told;
}

}  // namespace ultra::app

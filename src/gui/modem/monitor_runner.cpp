// monitor_runner.cpp - the monitor station on its own thread (monitor_runner.hpp).

#include "gui/modem/monitor_runner.hpp"

#include "gui/modem/monitor_traffic.hpp"
#include "gui/modem/monitor_utc.hpp"
#include "ultra/logging.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <utility>

namespace ultra {
namespace gui {

MonitorRunner::MonitorRunner() : MonitorRunner(Options{}) {}

MonitorRunner::MonitorRunner(const Options& options)
    : events_(options.event_capacity), ring_(kAudioQueueSamples), callbook_(options.callbook) {
    thread_ = std::thread(&MonitorRunner::run, this);
}

MonitorRunner::~MonitorRunner() {
    requestStop();
    if (thread_.joinable()) thread_.join();
}

void MonitorRunner::requestStop() {
    stop_.store(true, std::memory_order_release);
    wake_cv_.notify_all();
}

size_t MonitorRunner::available() const {
    return ring_tail_.load(std::memory_order_acquire) - ring_head_.load(std::memory_order_acquire);
}

void MonitorRunner::pushAudio(const float* samples, size_t count) {
    if (samples == nullptr || count == 0) return;
    const size_t tail = ring_tail_.load(std::memory_order_relaxed);
    const size_t head = ring_head_.load(std::memory_order_acquire);
    const size_t room = ring_.size() - (tail - head);
    const size_t n = std::min(count, room);
    if (n < count) dropped_samples_.fetch_add(count - n, std::memory_order_relaxed);
    const size_t at = tail % ring_.size();
    const size_t first = std::min(n, ring_.size() - at);
    std::memcpy(ring_.data() + at, samples, first * sizeof(float));
    std::memcpy(ring_.data(), samples + first, (n - first) * sizeof(float));
    ring_tail_.store(tail + n, std::memory_order_release);
    // No wake-up: the monitor's thread looks every block period (it never needs the producer's help
    // to make progress, and the producer never touches a lock).
}

bool MonitorRunner::popEvent(MonitorEvent& out) { return events_.pop(out); }

void MonitorRunner::run() {
    MonitorStation::Options station_options;
    station_options.callbook = callbook_;
    MonitorStation station(station_options);
    MonitorTraffic traffic;
    MonitorCopyTally tally;
    std::vector<MonitorEvent> batch;  // one block's events (reused: no allocation once grown)
    std::vector<float> block(kBlockSamples);
    uint64_t samples_done = 0;
    bool was_busy = false;
    LOG_MODEM(INFO, "[monitor] started");

    constexpr auto kBlockPeriod =
        std::chrono::microseconds(1000000 * kBlockSamples / kSampleRate);
    while (!stop_.load(std::memory_order_acquire)) {
        if (available() < kBlockSamples) {
            std::unique_lock<std::mutex> lock(wake_mutex_);
            wake_cv_.wait_for(lock, kBlockPeriod, [this] {
                return stop_.load(std::memory_order_acquire) || available() >= kBlockSamples;
            });
            continue;
        }
        const size_t head = ring_head_.load(std::memory_order_relaxed);
        const size_t at = head % ring_.size();
        const size_t first = std::min(kBlockSamples, ring_.size() - at);
        std::memcpy(block.data(), ring_.data() + at, first * sizeof(float));
        std::memcpy(block.data() + first, ring_.data(), (kBlockSamples - first) * sizeof(float));
        ring_head_.store(head + kBlockSamples, std::memory_order_release);

        station.setSeedSolveAllowed(available() < kSeedSolveBacklogSamples);
        station.feedAudio(block.data(), block.size());
        samples_done += block.size();
        carrier_sense_.observe(block.data(), block.size(), samples_done);  // the monitor's audio clock
        const int64_t now_ms = static_cast<int64_t>(samples_done * 1000 / kSampleRate);

        batch.clear();
        MonitorEvent ev;
        while (station.events().pop(ev)) {
            if (ev.kind == MonitorEvent::Kind::Frame) {
                last_decode_ms_.store(ev.t_ms, std::memory_order_relaxed);
            }
            tally.onEvent(ev);
            batch.push_back(std::move(ev));
        }
        tally.closeEnded(batch);
        // UTC: the audio this block ends with arrived about `backlog` before the newest sample
        // pushed, which arrived about now (monitor_utc.hpp, utcOfAudioMs).
        const auto backlog_ms = static_cast<int64_t>(available() * 1000 / kSampleRate);
        const int64_t utc_now_ms = utcNowMs();
        const auto stampUtc = [&](MonitorEvent& e) {
            e.utc_ms = utcOfAudioMs(e.t_ms, now_ms, backlog_ms, utc_now_ms);
        };
        for (MonitorEvent& e : batch) {
            std::vector<MonitorEvent> derived = traffic.onEvent(e);
            Bytes().swap(e.frame);  // the raw frame stays on the monitor's thread
            stampUtc(e);
            events_.push(std::move(e));
            for (auto& d : derived) {
                stampUtc(d);
                events_.push(std::move(d));
            }
        }
        for (auto& p : traffic.flushProgress(now_ms)) {
            stampUtc(p);
            events_.push(std::move(p));
        }

        const bool busy = carrier_sense_.busy(samples_done);
        channel_busy_.store(busy, std::memory_order_relaxed);
        if (busy && !was_busy) busy_since_ms_.store(now_ms, std::memory_order_relaxed);
        if (!busy) busy_since_ms_.store(-1, std::memory_order_relaxed);
        was_busy = busy;
        audio_ms_.store(now_ms, std::memory_order_relaxed);
        sessions_.store(station.followedSessions(), std::memory_order_relaxed);
        receivers_.store(station.receiverCount(), std::memory_order_relaxed);
        if (samples_done % kSampleRate < kBlockSamples) {  // once an audio second
            seed_solves_skipped_.store(station.joinStats().mcdpsk_solve_skipped,
                                       std::memory_order_relaxed);
        }
    }
    LOG_MODEM(INFO, "[monitor] stopped after %.1f s of audio (%llu samples dropped: behind real "
              "time; %llu events dropped: not drained)",
              static_cast<double>(samples_done) / kSampleRate,
              static_cast<unsigned long long>(dropped_samples_.load()),
              static_cast<unsigned long long>(events_.dropped()));
    finished_.store(true, std::memory_order_release);
}

}  // namespace gui
}  // namespace ultra

#pragma once

// The monitor on a sound card (docs/design/monitor.md, Shape): the card's callback queues what it
// hears and never waits; a thread of its own reads it. It plays silence and never keys.

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <span>
#include <thread>
#include <vector>

#include "app/heard_audio.hpp"
#include "audio/sound_card.hpp"
#include "audio/spsc_queue.hpp"
#include "base/sample_time.hpp"
#include "engine/member_points.hpp"
#include "engine/station_core.hpp"
#include "monitor/monitor.hpp"

namespace ultra::app {

class Listener final : public audio::CardCallback {
   public:
    // `shown` also gets the card's audio, for a frontend to draw. `known`: callsigns remembered.
    // Threading::Inline reads within the callback, for simulated time.
    Listener(engine::Threading threading, HeardQueue& shown, std::size_t period_samples,
             std::span<const wire::Callsign> known);
    ~Listener() override;  // the card has stopped; what is not read yet is not told
    Listener(const Listener&) = delete;
    Listener& operator=(const Listener&) = delete;

    bool period(std::span<const float> heard, std::span<float> played) override;

    // What the monitor told since the last look, and the records of the calls it is about.
    struct Told {
        std::vector<monitor::Heard> heard;
        std::vector<monitor::CallRecord> calls;
        std::vector<wire::Callsign> names;  // all it remembers; empty: nothing was told
        bool learned = false;               // one of them is new
        monitor::OnAir air;                 // as of the audio read last
        // The newest OFDM member's constellation since then, and the end of the last robust frame.
        std::optional<engine::MemberPoints> points;
        SampleTime robust_end = 0;
    };
    // One frontend thread, regularly: what is told waits for it. Never holds up the card.
    Told look();

    // The card's samples so far: the clock of Heard::at.
    SampleTime now() const { return noted_.load(std::memory_order_acquire); }
    // What of them is still to be read.
    SampleTime behind() const { return now() - read_.load(std::memory_order_acquire); }
    // Samples the reading fell too far behind for: it hears silence in their place.
    std::uint64_t lost() const { return lost_.load(std::memory_order_relaxed); }

   private:
    struct Block {
        SampleTime start = 0;
        std::size_t samples = 0;
        std::array<float, 512> audio{};
    };
    void queue(std::span<const float> heard);
    void run();
    void readQueued();
    void read(std::span<const float> audio, bool received);
    void tell();

    HeardTap tap_;
    audio::SpscQueue<Block> queue_;
    std::atomic<SampleTime> noted_{0};
    std::atomic<SampleTime> read_{0};
    std::atomic<std::uint64_t> lost_{0};
    std::atomic<std::uint64_t> wake_{0};
    std::atomic<bool> stop_{false};
    // The reading thread's; the callback's when inline.
    monitor::Monitor monitor_;
    std::vector<monitor::Heard> heard_;
    std::uint64_t names_added_ = 0;  // as told last
    engine::MemberPoints points_;
    // Between the reading thread and the frontend's, never the card's.
    std::mutex mutex_;
    Told told_;
    std::thread thread_;  // last: it uses all of the above
};

}  // namespace ultra::app

#pragma once

// The transmit side of the audio callback: plays one key-down at a time into the card's periods,
// keys the radio around it, and reports when it was on the air and when the station can hear
// again (docs/design/audio.md).
//
// Times. The callback sees card positions; a sample written at position p reaches the radio at
// p + output_latency. Every time this class reports is that air time, on the station's clock:
// what the peer hears and what the session announces. Capture is late the other way: the sample
// the card delivers at position j left the air at j - input_latency (Playout itself plays only;
// the engine converts what it hears).
//
// Threads: the control thread calls submit() and takeReport(); the audio callback calls period()
// and deaf(). They meet only in lock-free queues, and the callback never allocates or frees: a
// spent key-down's buffer travels back in its report, to be freed on the control thread.

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

#include "audio/spsc_queue.hpp"
#include "base/sample_time.hpp"

namespace ultra::audio {

enum class KeyingMethod : std::uint8_t {
    Ptt,  // CAT or RTS/DTR: the modem asserts PTT
    Vox,  // the radio keys on the audio itself; the modem never asserts PTT
};

// The radio and card as the operator configured them (the same quantities sim::KeyingConfig
// models), in samples.
struct KeyingTiming {
    KeyingMethod method = KeyingMethod::Ptt;
    SampleTime output_latency = 0;   // card position -> the radio's audio input
    SampleTime input_latency = 0;    // the air -> the card position the sample is captured at
    SampleTime command_latency = 0;  // PTT: the PTT line or CAT command -> the radio
    SampleTime tx_delay = 0;         // PTT: keyed -> audio reaches the air (T/R relay, PA)
    SampleTime ptt_tail = 0;         // PTT: held after the last audio sample
    SampleTime vox_attack = 0;       // VOX: audio the radio swallows before it keys
    SampleTime vox_hang = 0;         // VOX: keyed after the last non-zero sample
    SampleTime rx_recovery = 0;      // released -> the receiver hears again
};

// A key-down with no latest start.
inline constexpr SampleTime kNoLatestStart = std::numeric_limits<SampleTime>::max();

struct KeyDown {
    // The first sample of its frames on the air may not come before this.
    SampleTime not_before = 0;
    // Nor after this (and not before not_before): a key-down that would is never keyed - an
    // answer past its turn has lost its guarantee of the caller's window; its report says it
    // expired.
    SampleTime latest_start = kNoLatestStart;
    // VOX: the samples of `audio` before the frames, which key the radio (tx::voxLeadIn).
    std::size_t lead_in = 0;
    std::vector<float> audio;
};

// What happened to one key-down, in air time on the station's clock. An expired one was never on
// the air: no key, no deafness, no release; only `expired` and `spent` mean anything.
struct KeyDownReport {
    SampleTime frame_start;    // the frames' first sample on the air
    SampleTime frame_end;      // one past their last
    SampleTime released;       // the transmitter is off the air
    SampleTime hears_again;    // the receiver hears again: released + rx_recovery
    std::vector<float> spent;  // the key-down's buffer, to free off the callback
    bool expired = false;      // it could not start by its latest start: not keyed
};

// The longest a key-down's report can put between its frames' end on the air and the receiver
// hearing again (hears_again - frame_end), for callbacks of `period` samples: what a station
// announces as its deaf-after before it knows the report. PTT: the tail, or the release command's
// lead over the output latency, plus up to a period of waiting for a period start; VOX: the hang.
// The receiver's recovery in both.
SampleTime deafAfterBound(const KeyingTiming& timing, SampleTime period);

class Playout {
   public:
    // Up to `queued` key-downs waiting, and as many reports.
    Playout(const KeyingTiming& timing, std::size_t queued);

    // Control thread: false only when the queue is full. Preconditions (debug-checked):
    // lead_in < audio.size() (so the audio is not empty), and not_before <= latest_start - both
    // in air samples, inclusive, for the frames' first sample.
    bool submit(KeyDown&& key_down);
    bool takeReport(KeyDownReport& report);

    // Audio callback: the period that starts at card position `now`. Fills `played` (zeros
    // outside a key-down) and returns the PTT line for the period.
    bool period(SampleTime now, std::span<float> played);
    // Any thread: the PTT line the last period() returned. A release is not done until a period
    // has returned it low: the period that releases still returns it high.
    bool lineUp() const { return line_up_.load(std::memory_order_acquire); }

    // Audio callback: the station's receiver is deaf at air time `t` (keyed, or not yet
    // recovered). Capture reaches the engine late, so `t` may lie in an earlier key-down's span:
    // the last kDeafSpans spans are kept, overlapping ones merged; each holds at least one frame,
    // so they reach back far beyond any capture delay.
    bool deaf(SampleTime t) const;

    // Audio callback: a key-down is keyed or waiting.
    bool busy() const;
    // Control thread: whether a key-down submitted now could key in the period starting at
    // `period_start` - nothing holds the transmitter, and PTT has had its low period since the
    // last release - provided the report queue has room: a completion still waiting to be
    // published holds the next pop back until control takes a report.
    bool readyToKey(SampleTime period_start) const;
    // Control thread: whether the last release's low period still covers the period starting
    // at `period_start` - the card-position cutoff for scheduling a future period, true for
    // every position up to the last release, so not a record of past PTT states (released_at_
    // alone: busy() may flicker while the callback looks at an empty queue, a release only moves
    // while a key-down is active).
    bool heldLowAt(SampleTime period_start) const;
    // Any thread: the air time the radio last released (KeyDownReport::released); -1 before any.
    // Set before busy() turns false.
    SampleTime lastReleased() const { return last_released_.load(std::memory_order_acquire); }

    static constexpr std::size_t kDeafSpans = 8;

   private:
    struct DeafSpan {
        SampleTime from = 0;   // air time the receiver went deaf
        SampleTime until = 0;  // air time it hears again; kOpen while keyed
    };
    static constexpr SampleTime kOpen = std::numeric_limits<SampleTime>::max();

    bool ptt() const { return timing_.method == KeyingMethod::Ptt; }
    void startNext(SampleTime now, SampleTime end);
    void playInto(SampleTime now, std::span<float> played);
    void finish(SampleTime released);
    void expire();
    bool line(SampleTime now, std::span<float> played);  // period()'s work
    void goDeaf(SampleTime from);

    KeyingTiming timing_;
    SpscQueue<KeyDown> pending_;
    SpscQueue<KeyDownReport> reports_;
    KeyDown current_;
    KeyDownReport report_{};
    // Written by the callback, read by control (busy, readyToKey): active_ is set before a pop and
    // cleared after released_at_ is written, so control never sees a key-down nowhere.
    std::atomic<bool> active_{false};          // current_ holds a key-down
    bool keyed_ = false;                       // its PTT is up (Vox: its time has come)
    bool reporting_ = false;                   // report_ waits for room in reports_
    SampleTime audio_start_ = 0;               // card position of current_.audio[0]
    std::size_t played_ = 0;                   // samples of current_ played
    SampleTime ptt_until_ = 0;                 // card position PTT may fall at
    std::atomic<SampleTime> released_at_{-1};  // card position PTT last fell at
    std::atomic<SampleTime> last_released_{-1};
    std::atomic<bool> line_up_{false};
    std::array<DeafSpan, kDeafSpans> deaf_{};  // a ring; deaf_last_ is the newest
    std::size_t deaf_last_ = 0;
};

}  // namespace ultra::audio

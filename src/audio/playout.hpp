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
#include <memory>
#include <optional>
#include <span>
#include <utility>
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
    SampleTime output_spread = 0;    // how much sooner than output_latency it may get there
    SampleTime input_latency = 0;    // the air -> the card position the sample is captured at
    SampleTime command_latency = 0;  // PTT: the PTT line or CAT command -> the radio
    SampleTime command_spread = 0;   // PTT: how much sooner than command_latency it may arrive
    SampleTime tx_delay = 0;         // PTT: keyed -> audio reaches the air (T/R relay, PA)
    SampleTime ptt_tail = 0;         // PTT: held after the last audio sample
    SampleTime vox_attack = 0;       // VOX: audio the radio swallows before it keys
    SampleTime vox_hang = 0;         // VOX: keyed after the last non-zero sample
    SampleTime rx_recovery = 0;      // released -> the receiver hears again

    // A frame that must not start early is timed by the soonest its audio may get there, the end
    // of a key-down by the latest: neither cuts a frame nor meets a station still deaf.
    SampleTime soonestOutput() const { return output_latency - output_spread; }
};

// Under PTT, how long before the audio's first card position the command goes: it and the relay
// must reach the radio before the audio may. None on VOX.
SampleTime keyLead(const KeyingTiming& timing);

// A key-down's audio, its length fixed before it is submitted (audio.md, Appending a key-down).
// One producer appends in order and publishes each append (release); the callback plays only the
// published prefix (acquire). Neither resizes it, so the producer may append while the callback
// plays. Complete audio starts published whole.
class KeyDownAudio {
   public:
    explicit KeyDownAudio(std::size_t samples) : samples_(samples), end_(samples) {}
    explicit KeyDownAudio(std::vector<float> complete)
        : samples_(std::move(complete)), published_(samples_.size()), end_(samples_.size()) {}

    // The key-down's length: its capacity, or what was published when the producer closed it.
    std::size_t size() const { return end_.load(std::memory_order_acquire); }
    // The length it was made for: a burst's announced span (and its lead-in).
    std::size_t capacity() const { return samples_.size(); }
    std::size_t published() const { return published_.load(std::memory_order_acquire); }
    // The producer: writes `samples` after the published prefix, then publishes them; false, and
    // nothing written, when they would pass the end.
    bool append(std::span<const float> samples);
    // The producer's last append (a streamed burst's stop, tx::BurstStream): the key-down ends at
    // what is published, a clean end, not a missing sample.
    void close() { end_.store(published(), std::memory_order_release); }
    // The callback: the published prefix, read once per period.
    std::span<const float> prefix() const { return {samples_.data(), published()}; }

   private:
    std::vector<float> samples_;
    std::atomic<std::size_t> published_{0};
    std::atomic<std::size_t> end_;
};

struct KeyDown {
    // The first sample of its frames on the air may not come before this.
    SampleTime not_before = 0;
    // The first card position its frames may play from: when their first prefix is published,
    // rounded up to a callback start (engine.md, Turn timing). 0, a card's first position, holds
    // nothing back.
    SampleTime frames_ready = 0;
    // The latest its frames may start on the air: keyed only later than that it never reaches the
    // radio, and its report says so (first_missing 0, an empty frame span).
    SampleTime start_by = std::numeric_limits<SampleTime>::max();
    // The start of the period whose control step made it: where its producer scheduled it, with
    // `now` there in audioStart. The report's scheduled_start reads its frames' start from it.
    SampleTime decided = 0;
    // VOX: the samples of `audio` before the frames, which key the radio (tx::voxLeadIn).
    std::size_t lead_in = 0;
    // Owned here from submission to the report; never empty. The producer may keep appending
    // through a pointer it kept until it is done, and frees nothing.
    std::unique_ptr<KeyDownAudio> audio;
};

// What happened to one key-down, in air time on the station's clock.
struct KeyDownReport {
    // The audio the radio radiates, [on_air_start, on_air_end): from the lead-in past a VOX's
    // attack (a render wait's tone included; a PTT lead whole) to the last sample played. On SSB
    // the PA dissipates only while there is audio, so this is the key-down's load (the duty
    // meter's span). on_air_end is frame_end unless the audio ended inside the lead-in, or a cut
    // released PTT: the PA may work until the command's latest arrival.
    SampleTime on_air_start;
    SampleTime on_air_end;
    SampleTime frame_start;  // the frames' first sample on the air
    // Where its producer scheduled that sample: audioStart at the decision (KeyDown::decided),
    // plus the lead-in and output latency. frame_start is later only when Playout keyed it later
    // than its producer planned (a key-down handed over late): Playout keys it at once and the
    // difference is the late key.
    SampleTime scheduled_start;
    SampleTime frame_end;  // one past the last sample played, or that a cut surely let out
    // Where the frames were announced to end: frame_start plus the key-down's capacity less its
    // lead-in. frame_end on a whole key-down; later when it was closed early or a fault ended it.
    // The peer answers there, so the ACK window opens there.
    SampleTime planned_end;
    SampleTime released;     // the transmitter is off the air
    SampleTime hears_again;  // the receiver hears again: released + rx_recovery
    // A transmit fault: the sample of `spent` that was due on the card before it was published,
    // where Playout ended the key-down (frame_end follows the audio actually sent); 0 on a skipped
    // one. None on a whole key-down.
    std::optional<std::size_t> first_missing;
    // It missed its latest start (KeyDown::start_by): nothing was keyed. frame_start and
    // planned_end are where its frames would have been.
    bool skipped = false;
    std::unique_ptr<KeyDownAudio> spent;  // the key-down's buffer, to free off the callback
};

// The card position a key-down's audio starts at when Playout keys it in the period starting at
// `now`: its frames' not_before less the output latency and the lead-in, the PTT command and relay
// lead past `now`, and its frames' readiness less the lead-in, whichever is latest.
SampleTime audioStart(const KeyingTiming& timing, SampleTime not_before, std::size_t lead_in,
                      SampleTime frames_ready, SampleTime now);
// VOX: the lead-in a key-down keyed in the period starting at `now` needs so that its frames start
// at their readiness and not before `lead_in` (the attack and margin) ends: longer than `lead_in`
// only while the render is the later (audio.md, Appending a key-down).
std::size_t voxLeadFor(const KeyingTiming& timing, SampleTime not_before, std::size_t lead_in,
                       SampleTime frames_ready, SampleTime now);

// The longest a key-down's report can put between its frames' end on the air and the receiver
// hearing again (hears_again - frame_end), for callbacks of `period` samples: what a station
// announces as its deaf-after before it knows the report. PTT: the tail and the command's
// spread, or the release command's lead over the output latency, plus up to a period of waiting for
// a period start; VOX: the hang. The receiver's recovery in both.
SampleTime deafAfterBound(const KeyingTiming& timing, SampleTime period);

class Playout {
   public:
    // Up to `queued` key-downs waiting, and as many reports.
    Playout(const KeyingTiming& timing, std::size_t queued);

    // Control thread: false when the queue is full. The key-down's audio must not be empty.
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

    // Any thread: takes the transmitter off the air at once. From the next period on nothing keys
    // or plays: the key-down under way ends there, unfinished, and those waiting are skipped. Until
    // the control thread, every report read, says resume() with the number this returned.
    std::uint32_t cut() { return cuts_.fetch_add(1, std::memory_order_acq_rel) + 1; }
    void resume(std::uint32_t cut) { resumed_.store(cut, std::memory_order_release); }

    // Audio callback: a key-down is keyed or waiting.
    bool busy() const;
    // Control thread: whether a key-down submitted now could key in the period starting at
    // `period_start` - nothing holds the transmitter, and PTT has had its low period since the
    // last release.
    bool readyToKey(SampleTime period_start) const;
    // Any thread: the air time the radio last released (KeyDownReport::released); -1 before any.
    // Set before busy() turns false.
    SampleTime lastReleased() const { return last_released_.load(std::memory_order_acquire); }

    // Any thread: the latest keyed key-down's radiated audio, [start, end) in air time (its
    // report's on_air_start and on_air_end), end at the largest SampleTime while it still plays;
    // start -1 before the first. It stays until the next key-down keys, so a reader that has the
    // report sees the same span again (the duty meter matches them by start).
    struct OnAir {
        SampleTime start;
        SampleTime end;
    };
    OnAir onAir() const;

    static constexpr std::size_t kDeafSpans = 8;

   private:
    struct DeafSpan {
        SampleTime from = 0;   // air time the receiver went deaf
        SampleTime until = 0;  // air time it hears again; kOpen while keyed
    };
    static constexpr SampleTime kOpen = std::numeric_limits<SampleTime>::max();

    bool ptt() const { return timing_.method == KeyingMethod::Ptt; }
    // The current key-down's first radiated sample, on the air, for its lead's first sample at
    // `lead_air`. PTT radiates the whole lead. A VOX swallows its attack from the sample that
    // keyed it (the lead's first, so the rising ramp is counted, conservatively), and stays keyed
    // through its hang: a lead that starts inside the last key-down's hang, or at its release,
    // continues that key, its attack already spent (or still running). Never past the frames'
    // first sample. Called once a key-down, at its keying: both publications use it.
    SampleTime radiatedStart(SampleTime lead_air);
    void startNext(SampleTime now, SampleTime end);
    void playInto(SampleTime now, std::span<float> played);
    // The key-down's last sample played was before `next_card`.
    void endAudio(SampleTime next_card);
    void stopNow(SampleTime now);  // cut(): the key-down under way
    bool cutting() const {
        return cuts_.load(std::memory_order_acquire) != resumed_.load(std::memory_order_acquire);
    }
    void skip(SampleTime frames);  // the active key-down cannot start in time
    void finish(SampleTime released);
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
    SampleTime radiated_start_ = 0;            // radiatedStart's, for this key-down
    SampleTime vox_keyed_at_ = 0;              // VOX: the air time the radio's key began
    std::size_t played_ = 0;                   // samples of current_ played
    bool audio_ended_ = false;                 // every sample played, or a fault ended it
    SampleTime audio_end_ = 0;                 // card position after the last sample played
    SampleTime ptt_until_ = 0;                 // card position PTT may fall at
    std::atomic<SampleTime> released_at_{-1};  // card position PTT last fell at
    std::atomic<SampleTime> last_released_{-1};
    // onAir's, a seqlock: the callback makes the version odd, writes the pair, then makes it
    // even; a reader retries while it is odd or has moved. The callback never waits on a reader.
    void publishOnAir(SampleTime start, SampleTime end);
    std::atomic<std::uint64_t> on_air_version_{0};
    std::atomic<SampleTime> on_air_start_{-1};
    std::atomic<SampleTime> on_air_end_{-1};
    std::atomic<bool> line_up_{false};
    std::atomic<std::uint32_t> cuts_{0};
    std::atomic<std::uint32_t> resumed_{0};    // the last cut the control thread is done with
    std::array<DeafSpan, kDeafSpans> deaf_{};  // a ring; deaf_last_ is the newest
    std::size_t deaf_last_ = 0;
};

}  // namespace ultra::audio

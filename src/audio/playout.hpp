#pragma once

// The transmit side of the audio callback: plays one key-down at a time into the card's periods,
// asserts PTT around it, and reports when it actually went out (docs/design/audio.md).
//
// Threads: the control thread calls submit() and takeReport(); the audio callback calls period().
// They meet only in lock-free queues, and the audio callback never allocates or frees: a spent
// key-down's buffer travels back in its report, to be freed on the control thread.

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "audio/spsc_queue.hpp"
#include "base/sample_time.hpp"

namespace ultra::audio {

enum class KeyingMethod : std::uint8_t {
    Ptt,  // CAT or RTS/DTR: the modem asserts PTT
    Vox,  // the radio keys on the audio itself; the modem never asserts PTT
};

struct KeyingTiming {
    KeyingMethod method = KeyingMethod::Ptt;
    // PTT: asserted this long before the first audio sample (command latency + the radio's T/R
    // and PA delay), and held this long after the last.
    SampleTime ptt_lead = 0;
    SampleTime ptt_tail = 0;
};

struct KeyDown {
    SampleTime not_before = 0;  // the first sample its audio may start at (ptt_lead before it)
    std::vector<float> audio;
};

// What happened to one key-down, in the station's sample clock.
struct KeyDownReport {
    SampleTime first_audio;    // its first sample went out here
    SampleTime last_audio;     // and its last here
    SampleTime released;       // PTT released (Vox: last_audio)
    std::vector<float> spent;  // the key-down's buffer, to free off the callback
};

class Playout {
   public:
    // Up to `queued` key-downs waiting, and as many reports.
    Playout(const KeyingTiming& timing, std::size_t queued);

    // Control thread: false when the queue is full. The key-down's audio must not be empty.
    bool submit(KeyDown&& key_down);
    bool takeReport(KeyDownReport& report);

    // Audio callback: the period that starts at sample `now`. Fills `played` (zeros outside a
    // key-down) and returns the PTT line for the period.
    bool period(SampleTime now, std::span<float> played);

    // Audio callback: a key-down is keyed or waiting.
    bool busy() const;

   private:
    void startNext(SampleTime now);
    void playInto(SampleTime now, std::span<float> played);
    void finish(SampleTime released);

    KeyingTiming timing_;
    SpscQueue<KeyDown> pending_;
    SpscQueue<KeyDownReport> reports_;
    KeyDown current_;
    KeyDownReport report_{};
    bool active_ = false;     // current_ holds a key-down
    bool keyed_ = false;      // its PTT is up (Vox: its time has come)
    bool reporting_ = false;  // report_ waits for room in reports_
    SampleTime audio_start_ = 0;
    std::size_t played_ = 0;  // samples of current_ played
    SampleTime ptt_until_ = 0;
};

}  // namespace ultra::audio

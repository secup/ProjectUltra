#pragma once

// What is on the air and cannot be read (docs/design/monitor.md): the frequency's sensor
// (rx/channel_sense.hpp) held against what the receivers are reading.

#include <optional>
#include <span>

#include "base/sample_time.hpp"
#include "monitor/heard.hpp"
#include "rx/channel_sense.hpp"

namespace ultra::monitor {

class AirWatch {
   public:
    // `heard`: false for audio that stands for some that was lost.
    void push(std::span<const float> audio, bool heard) { sense_.push(audio, heard); }
    // Up to `now`; `reading`: a frame is under way; `decided`: every frame that starts before it
    // was told, for a chirp is found seconds after it began. The signal that ended, if one did
    // unread.
    std::optional<NotReadable> step(SampleTime now, SampleTime decided, bool reading);
    // The stream ended.
    std::optional<NotReadable> finish();

    OnAir air() const;

   private:
    std::optional<NotReadable> end();
    SampleTime unread() const;  // 0: no longer than a call's own signals go without a frame

    rx::ChannelSense sense_{Band::Wide};  // which holds the 500 Hz band
    bool reading_ = false;
    std::optional<SampleTime> since_;  // the signal's first sign, or its last frame's end
    SampleTime last_ = 0;              // and its last sign
    SampleTime decided_ = 0;
    std::optional<rx::HeardSignal> signal_;  // the latest, one with a frequency before others
};

}  // namespace ultra::monitor

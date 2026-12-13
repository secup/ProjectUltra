#pragma once

// A card whose periods stopped coming. A lost device (unplugged USB, a driver that hangs, another
// program taking it exclusively) stops the card's callbacks: nothing inside a callback can count
// what never runs, and the station's sample clock stops with them - deaf and mute, with no fault
// counted. The watchdog sees it from outside: the card's delivered-period count read on the control
// thread against a monotonic clock.

#include <cstddef>
#include <cstdint>
#include <optional>

#include "base/sample_time.hpp"

namespace ultra::audio {

// The longest gap the control thread may see between two of a working card's periods, in samples:
// four periods (the callback's jitter), the card's buffering each way (a backend may run a
// buffer's worth late) and the control thread's own poll interval (it sees a count change up to a
// poll late).
SampleTime cardStallBound(std::size_t period_samples, SampleTime buffered, SampleTime poll);

class CardWatchdog {
   public:
    // `start_allowance`: the time the card may take from start to its first period; `bound`: the
    // longest gap after it (cardStallBound). Both in samples of the clock `stalled` is given.
    CardWatchdog(SampleTime start_allowance, SampleTime bound);

    // Control thread, from the card's start: `delivered` the card's period count, `now` a
    // monotonic clock in samples (from 0 at the card's start). True once no period has come for
    // the allowance (none yet) or the bound (since the last), and from then on: a stalled card's
    // station has lost its clock, whatever the card does after.
    bool stalled(std::uint64_t delivered, SampleTime now);

    // The clock time of the last change seen; nothing before the first period.
    std::optional<SampleTime> lastProgress() const { return last_change_; }

   private:
    SampleTime start_allowance_;
    SampleTime bound_;
    std::uint64_t delivered_ = 0;
    std::optional<SampleTime> last_change_;
    bool stalled_ = false;
};

}  // namespace ultra::audio

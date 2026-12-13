#include "audio/card_watchdog.hpp"

#include <cassert>

namespace ultra::audio {

SampleTime cardStallBound(std::size_t period_samples, SampleTime buffered, SampleTime poll) {
    return 4 * static_cast<SampleTime>(period_samples) + buffered + poll;
}

CardWatchdog::CardWatchdog(SampleTime start_allowance, SampleTime bound)
    : start_allowance_(start_allowance), bound_(bound) {
    assert(start_allowance > 0 && bound > 0);
}

bool CardWatchdog::stalled(std::uint64_t delivered, SampleTime now) {
    if (stalled_) return true;
    if (delivered != delivered_) {
        delivered_ = delivered;
        last_change_ = now;
        return false;
    }
    stalled_ = last_change_ ? now - *last_change_ > bound_ : now > start_allowance_;
    return stalled_;
}

}  // namespace ultra::audio

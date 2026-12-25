#include "monitor/air_watch.hpp"

#include <algorithm>
#include <utility>

namespace ultra::monitor {

namespace {

// A call's own tone ACK is a signal with no frame under way: at most 2 s at 500 Hz, 144 bits, and
// the sensor's window of 1.4 s behind it. The rest is margin.
constexpr SampleTime kLongestUnframed = samplesFromMs(5000);

}  // namespace

std::optional<NotReadable> AirWatch::step(SampleTime now, SampleTime decided, bool reading) {
    reading_ = reading;
    decided_ = decided;
    if (reading) return end();
    const rx::ChannelReading& air = sense_.reading();
    if (air.use == rx::ChannelUse::Busy) {
        last_ = now - air.clear_for;
        if (!since_) since_ = last_;
        if (!signal_ || !signal_->frequency_hz || (air.signal && air.signal->frequency_hz))
            signal_ = air.signal;
    }
    // A voice reads clear in its pauses.
    const bool over = air.use == rx::ChannelUse::Clear && decided >= last_ &&
                      air.clear_for >= rx::ChannelSense::clearSamples(Band::Wide);
    return over ? end() : std::nullopt;
}

std::optional<NotReadable> AirWatch::finish() {
    return end();
}

OnAir AirWatch::air() const {
    return {.reading = reading_, .channel = sense_.reading(), .unread_for = unread()};
}

SampleTime AirWatch::unread() const {
    if (!since_) return 0;
    const SampleTime length = std::min(last_, decided_) - *since_;
    return length < kLongestUnframed ? 0 : length;
}

std::optional<NotReadable> AirWatch::end() {
    const SampleTime length = unread();
    const std::optional<SampleTime> since = std::exchange(since_, std::nullopt);
    const std::optional<rx::HeardSignal> signal = std::exchange(signal_, std::nullopt);
    if (!since || length == 0) return std::nullopt;
    return NotReadable{.start = *since, .samples = length, .signal = signal};
}

}  // namespace ultra::monitor

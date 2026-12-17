#include "engine/duty_meter.hpp"

#include <algorithm>
#include <cassert>

namespace ultra::engine {

DutyMeter::DutyMeter(SampleTime window) : window_(window) {
    assert(window > 0);
}

void DutyMeter::keyed(SampleTime start, SampleTime end) {
    assert(end >= start);
    assert(spans_.empty() || start >= spans_.back().end);
    // A span that ended a window before this one started cannot reach any later reading.
    while (!spans_.empty() && spans_.front().end <= start - window_)
        spans_.pop_front();
    if (end > start) spans_.push_back({.start = start, .end = end});
}

double DutyMeter::duty(SampleTime now, std::optional<Span> playing) const {
    const SampleTime from = now - window_;
    const auto inside = [&](const Span& span) {
        return std::max<SampleTime>(0, std::min(span.end, now) - std::max(span.start, from));
    };
    SampleTime on = 0;
    for (const Span& span : spans_)
        on += inside(span);
    const bool reported = !spans_.empty() && playing && spans_.back().start == playing->start;
    if (playing && !reported) on += inside(*playing);
    return static_cast<double>(on) / static_cast<double>(window_);
}

}  // namespace ultra::engine

#pragma once

// A decoded robust frame's place on the air, measured on its own decoded bits: what the session's
// drift model (sync::ClockTracker) learns the sender's sound card from (docs/design/rx.md, Drift).
// It never re-slices the frame.

#include <optional>
#include <span>

#include "dsp/fft.hpp"

namespace ultra::rx {

// Where a frame was read in the analytic span and how far it may lie from there.
struct TimingSearch {
    double first;   // its first symbol where it was read
    double stride;  // receiver samples per symbol: 1024 at the clock ratio it was read at
    double cfo_hz;  // the CFO it was read at
    double reach;   // the farthest it may lie from where it was read, samples
};

// A frame's sender sample `at` (counted from its first) was heard `lag` receiver samples after
// where it was read: first + at * stride / 1024.
struct FrameTiming {
    double at;
    double lag;
};

// The frame's timing against `reference`, the frame phy modulates from its decoded bits on the
// sender's clock. nullopt when the span does not hold a block of it over the whole search.
std::optional<FrameTiming> measureFrame(std::span<const dsp::Complex> analytic,
                                        std::span<const float> reference,
                                        const TimingSearch& search);

}  // namespace ultra::rx

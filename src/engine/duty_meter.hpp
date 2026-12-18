#pragma once

// The transmitter's running key-down duty (docs/design/engine.md, Duty): the fraction of the last
// `window` samples its audio was on the air. The operator reads it; with a rig limit set the
// station also warns, and never holds the sender. On SSB the PA dissipates only while there is
// audio to send, so a key-down counts from its first radiated sample (the lead past a VOX's attack,
// the whole lead under PTT) to its audio's last.

#include <deque>
#include <optional>

#include "base/sample_time.hpp"

namespace ultra::engine {

class DutyMeter {
   public:
    explicit DutyMeter(SampleTime window);

    // A key-down's audio was on the air over [start, end) (KeyDownReport's on_air_start and
    // on_air_end, the radiated lead included); key-downs come in order and never overlap.
    void keyed(SampleTime start, SampleTime end);

    struct Span {
        SampleTime start;
        SampleTime end;
    };

    // The fraction of [now - window, now) on the air, in [0, 1]: the key-downs reported, and
    // `playing`, the one still on the air or not yet reported (Playout::onAir, its end
    // clipped to `now`), unless it is the last one reported.
    double duty(SampleTime now, std::optional<Span> playing = std::nullopt) const;

    SampleTime window() const { return window_; }

   private:
    SampleTime window_;
    std::deque<Span> spans_;
};

}  // namespace ultra::engine

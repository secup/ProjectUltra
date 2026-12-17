#pragma once

// What each simulated radio actually did, on the air's master clock: when its transmitter was
// keyed, when its audio reached the air, when it played audio the radio never sent, and when its
// receiver was deaf. The truth a transfer's accounting is checked against (docs/design/sim.md, The
// air's record): the stations report what they meant to do, this records what the radios did.

#include <vector>

#include "base/sample_time.hpp"
#include "sim/keying.hpp"

namespace ultra::sim {

// Air samples [begin, end).
struct AirSpan {
    SampleTime begin = 0;
    SampleTime end = 0;

    bool operator==(const AirSpan&) const = default;
};

// One station's spans, each list in time order, each span maximal: two spans of one list never
// touch.
struct StationAirSpans {
    std::vector<AirSpan> keyed;    // the transmitter keyed, from key-on to release
    std::vector<AirSpan> on_air;   // its audio passes to the air: keyed, past the PTT's relay
                                   // delay or the VOX attack, through the VOX hang
    std::vector<AirSpan> clipped;  // it played non-zero audio the radio did not put on the air
    std::vector<AirSpan> deaf;     // its receiver hears nothing: keyed, then the relay recovery
};

// Builds a station's spans one air sample at a time.
class AirSpanRecorder {
   public:
    // Air sample `at`, which follows the previous step's: the radio's state and the audio its
    // station played there.
    void step(SampleTime at, const KeyState& state, float audio);

    const StationAirSpans& spans() const { return spans_; }

   private:
    StationAirSpans spans_;
};

}  // namespace ultra::sim

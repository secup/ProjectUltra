#include "sim/air_spans.hpp"

#include <cassert>

namespace ultra::sim {

namespace {

// Extends the list's last span when it ends at `at`, else opens one there.
void mark(std::vector<AirSpan>& spans, bool active, SampleTime at) {
    if (!active) return;
    if (!spans.empty() && spans.back().end == at) {
        ++spans.back().end;
        return;
    }
    assert(spans.empty() || spans.back().end < at);
    spans.push_back({.begin = at, .end = at + 1});
}

}  // namespace

void AirSpanRecorder::step(SampleTime at, const KeyState& state, float audio) {
    mark(spans_.keyed, state.keyed, at);
    mark(spans_.on_air, state.on_air, at);
    mark(spans_.clipped, audio != 0.0f && !state.on_air, at);
    mark(spans_.deaf, state.receiver_deaf, at);
}

}  // namespace ultra::sim

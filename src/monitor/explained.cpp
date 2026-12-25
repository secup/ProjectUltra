#include "monitor/explained.hpp"

#include <algorithm>

#include "sync/burst_places.hpp"
#include "sync/chirp.hpp"

namespace ultra::monitor {

AirSpan chirpOf(const rx::FrameEvidence& evidence) {
    const auto samples = static_cast<SampleTime>(
        sync::anchorSamples(sync::chirpOf(evidence.band, evidence.chirp_length)));
    return {.start = evidence.start, .end = evidence.start + samples};
}

void Explained::addAnswer(const AirSpan& ack) {
    std::erase_if(spans_, [&ack](const Entry& entry) {
        return entry.answer && ack.start < entry.span.end && ack.end > entry.span.start;
    });
    add(ack);
}

bool Explained::covers(const AirSpan& chirp) const {
    const SampleTime middle = chirp.start + (chirp.end - chirp.start) / 2;
    return std::ranges::any_of(spans_, [&](const Entry& entry) {
        const auto holds = [&entry](SampleTime at) {
            return at >= entry.span.start && at < entry.span.end;
        };
        return holds(chirp.start) || holds(middle);
    });
}

void Explained::forget(SampleTime before) {
    std::erase_if(spans_, [before](const Entry& entry) { return entry.span.end < before; });
}

}  // namespace ultra::monitor

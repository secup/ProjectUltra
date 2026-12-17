#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <vector>

#include "transfer_sweep/air_timeline.hpp"
#include "transfer_sweep/member_outcomes.hpp"

namespace ultra::sweep {

struct RadioLog {
    const sim::StationAirSpans& spans;
    SampleTime announced;  // deaf-after on this station's clock
};

struct AirCost {
    std::vector<AirSlice> rows;
    std::array<SampleTime, static_cast<std::size_t>(AirUse::Count)> samples{};
    TimelineCheck check;
    std::optional<SampleTime> late;  // first key past the envelope, on the air clock
    SampleTime clipped = 0;          // clipped inside a reported frame, already in the timeline
    std::size_t survived = 0;        // useful members decoded through partial deafness
};

// Classify once, then check and sum those same rows, even when the timeline isn't written.
AirCost airCost(const AuditCall& call, const MemberOutcomes& outcomes, RadioLog sender,
                RadioLog receiver);

}  // namespace ultra::sweep

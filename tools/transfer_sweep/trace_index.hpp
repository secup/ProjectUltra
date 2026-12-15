#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "transfer_sweep/trace.hpp"

namespace ultra::sweep {

// Local identifiers are scoped to one station's call, not shared over the air.
struct BurstPair {
    std::uint32_t turn;
    std::uint32_t burst;
};

struct TraceIndex {
    // A one-to-one match in air order is sorted on both station IDs.
    std::vector<BurstPair> pairs;
    std::string sent_rungs;
};

std::optional<TraceIndex> indexTrace(const CallLog& log);

}  // namespace ultra::sweep

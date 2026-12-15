#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "sim/air.hpp"

namespace ultra::sweep {

// Both trace anchors have already been corrected for the station's card
// latency. The radio delay remains. All errors are measured on B's clock.
struct BurstAlignment {
    double ratio;
    double offset;
    double tolerance;
};

BurstAlignment alignmentOf(const sim::LinkTruth& truth, std::size_t output_latency,
                           std::size_t input_latency, std::size_t cp_samples);

struct BurstMatches {
    std::vector<std::optional<std::size_t>> settlement_for_turn;
    std::vector<std::optional<std::size_t>> turn_for_settlement;
};

// Inputs are the two streams of trace anchors in time order, one call only.
// Empty entries preserve losses and unmatched detections. Reject a pairing
// if either anchor has two possible counterparts.
std::optional<BurstMatches> matchBursts(std::span<const SampleTime> keyed,
                                        std::span<const SampleTime> settled,
                                        const BurstAlignment& clock);

}  // namespace ultra::sweep

#include "transfer_sweep/burst_alignment.hpp"

#include <algorithm>
#include <cmath>

namespace ultra::sweep {

BurstAlignment alignmentOf(const sim::LinkTruth& truth, std::size_t output_latency,
                           std::size_t input_latency, std::size_t cp_samples) {
    // Air::truth maps A software output to B software input. Take both
    // buffers out exactly once. Use sync_cost's one-CP association radius.
    const double offset = truth.offset_samples - static_cast<double>(input_latency) -
                          truth.clock_ratio * static_cast<double>(output_latency);
    return {truth.clock_ratio, offset, static_cast<double>(cp_samples) * truth.clock_ratio};
}

std::optional<BurstMatches> matchBursts(std::span<const SampleTime> keyed,
                                        std::span<const SampleTime> settled,
                                        const BurstAlignment& clock) {
    if (!std::isfinite(clock.ratio) || clock.ratio <= 0 || !std::isfinite(clock.offset) ||
        !std::isfinite(clock.tolerance) || clock.tolerance <= 0 || !std::ranges::is_sorted(keyed) ||
        !std::ranges::is_sorted(settled))
        return std::nullopt;

    BurstMatches pairs;
    pairs.settlement_for_turn.resize(keyed.size());
    pairs.turn_for_settlement.resize(settled.size());
    std::size_t first = 0;
    for (std::size_t turn = 0; turn < keyed.size(); ++turn) {
        const double at = static_cast<double>(keyed[turn]) * clock.ratio + clock.offset;
        if (!std::isfinite(at)) return std::nullopt;
        const auto error = [&](std::size_t i) { return static_cast<double>(settled[i]) - at; };
        while (first < settled.size() && error(first) < -clock.tolerance)
            ++first;
        if (first == settled.size() || error(first) > clock.tolerance) continue;
        // Keep first at the matched entry. A later turn must not claim the
        // same settlement, even if the second candidate is slightly closer.
        if (pairs.turn_for_settlement[first] ||
            (first + 1 < settled.size() && error(first + 1) <= clock.tolerance))
            return std::nullopt;
        pairs.settlement_for_turn[turn] = first;
        pairs.turn_for_settlement[first] = turn;
    }
    return pairs;
}

}  // namespace ultra::sweep

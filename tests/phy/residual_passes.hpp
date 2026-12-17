#pragma once

#include <cstddef>
#include <span>
#include <utility>
#include <vector>

#include "phy/ofdm_prior.hpp"

namespace ultra::phy::test {

// Keep each pass, including repeats, to test for cycles and the selected final reading.
inline std::vector<std::vector<double>> residualTrace(const OfdmTables& tables,
                                                      const OfdmCells& cells,
                                                      const ChannelInputs& inputs, int passes) {
    std::vector<std::vector<double>> trace;
    if (!channelInputsFit(tables, cells, inputs) || passes < 1) return trace;
    trace.reserve(static_cast<std::size_t>(passes));  // weights views the last: no reallocation
    const std::vector<std::size_t> floor_readings = prior::ltsReadings(inputs);
    std::span<const double> weights = inputs.noise;
    for (int pass = 0; pass < passes; ++pass) {
        ChannelInputs again = inputs;
        again.noise = weights;
        ResidualNoise next =
            prior::residualPass(tables, cells, again, inputs.noise, floor_readings);
        if (next.noise.empty()) return {};
        trace.push_back(std::move(next.noise));
        weights = trace.back();
    }
    return trace;
}

}  // namespace ultra::phy::test

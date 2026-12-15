#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

#include "sweep_common/options.hpp"
#include "transfer_sweep/run.hpp"

namespace ultra::sweep {

// Keep the reserved block in rate.md untouched even if a requested
// range would span it or wrap around.
constexpr bool unreservedSeeds(std::uint64_t first, std::uint64_t count) {
    if (count == 0 || count - 1 > std::numeric_limits<std::uint64_t>::max() - first) return false;
    return first > 55400 || first + (count - 1) < 54201;
}

constexpr bool validCallSeeds(std::uint64_t first, std::uint64_t count) {
    return count >= 5 && unreservedSeeds(first, count);  // SPEC minimum per cell
}

struct Plan {
    TransferCell cell;
    std::vector<double> snrs;
    std::string fading_name = "awgn";
    double sigma_db = 0.0;  // Nonzero only for rate.md's random slow fade.
    double tau_s = 0.0;
    std::uint64_t seeds = 5;
    std::uint64_t first_seed = 1;
    std::uint64_t jobs = 1;
    std::uint64_t required = 0;
    std::string arm;
    std::filesystem::path output;
};

// With --arm, evaluate whole OFDM calls. Both arms currently run the
// production sender's recovery and no receiver commands.
bool configureCalls(Plan& plan, const Options& options);
bool configureLevels(Plan& plan, const Options& options);
sim::LevelProfile levelFor(const Plan& plan, std::uint64_t seed);
TransferCell trialFor(const Plan& plan, std::size_t row, std::uint64_t seed);
int measureCalls(const Plan& plan);

}  // namespace ultra::sweep

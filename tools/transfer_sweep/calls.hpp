#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include "sweep_common/options.hpp"
#include "transfer_sweep/run.hpp"

namespace ultra::sweep {

struct Plan {
    TransferCell cell;
    std::vector<double> snrs;
    std::string fading_name = "awgn";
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
int measureCalls(const Plan& plan);

}  // namespace ultra::sweep

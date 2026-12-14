#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "sync_cost/trial.hpp"

namespace ultra::synccost {

struct Plan {
    Setup setup;
    std::string fading;
    std::vector<double> snrs;
    std::uint64_t frames;
    std::uint64_t seed;
    std::uint64_t noise_seconds;
    std::string outcomes;
};

void report(const Plan& plan);
void checkCounts();

}  // namespace ultra::synccost

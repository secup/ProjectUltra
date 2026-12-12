#pragma once

// ack_probe's command line, read strictly, and its trials run over worker threads.

#include <cstdint>
#include <exception>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <thread>
#include <vector>

#include "ack_probe/trial.hpp"

namespace ultra::ackprobe {

struct Plan {
    bool noise = false;  // the noise mode, else fer
    std::vector<double> snrs;
    std::string fading_name = "awgn";
    Channel channel;
    std::uint64_t trials = 0;
    std::uint64_t seed = 1;  // trial t runs on seed + t
    std::uint64_t jobs = 1;
    bool require_all = false;
};

// The mode, then `--key value` pairs the mode knows, each at most once; none if anything is off.
std::optional<Plan> planOf(std::span<const std::string> args);

// A b-bit check on a candidate block: the low b bits of a CRC-24 (0x864CFB) over all but its last
// 3 bytes, against those bytes. On a block that is noise, it passes with probability 2^-b.
bool checkPasses(std::span<const std::uint8_t> block, int bits);

// Every trial's result in trial order, whatever the jobs: trial t is `trial(plan.seed + t)`.
template <typename Trial>
auto runTrials(const Plan& plan, Trial trial) {
    std::vector<decltype(trial(std::uint64_t{}))> results(plan.trials);
    std::exception_ptr failure;
    std::mutex failure_lock;
    std::vector<std::thread> workers;
    for (std::uint64_t j = 0; j < plan.jobs; ++j)
        workers.emplace_back([&, j] {
            try {
                for (std::uint64_t t = j; t < plan.trials; t += plan.jobs)
                    results[t] = trial(plan.seed + t);
            } catch (...) {
                const std::scoped_lock lock(failure_lock);
                failure = std::current_exception();
            }
        });
    for (std::thread& worker : workers)
        worker.join();
    if (failure) std::rethrow_exception(failure);
    return results;
}

}  // namespace ultra::ackprobe

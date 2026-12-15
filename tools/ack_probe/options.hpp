#pragma once

// ack_probe's command line, read strictly, and its trials run over worker threads.

#include <cstdint>
#include <exception>
#include <functional>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "ack_probe/trial.hpp"

namespace ultra::ackprobe {

struct Plan {
    bool noise = false;  // the noise mode, else fer
    std::vector<double> snrs{};
    std::string fading_name = "awgn";
    Channel channel{};
    std::uint64_t trials = 0;
    std::uint64_t seed = 1;  // trial t runs on seed + t
    std::uint64_t jobs = 1;
    bool require_all = false;
    bool misses = false;  // fer: a line per failed trial, its timing against the truth
    // noise: another call's ACK in the window at this SNR, dB; none: noise alone
    std::optional<double> mismatched_db = std::nullopt;
};

// The mode, then `--key value` pairs the mode knows, each at most once; none if anything is off.
std::optional<Plan> planOf(std::span<const std::string> args);

// Starts a worker thread; the self-test's stands in to fail a start.
using Spawn = std::function<std::thread(std::function<void()>)>;
inline std::thread startThread(std::function<void()> work) {
    return std::thread(std::move(work));
}

// Every trial's result in trial order, whatever the jobs: trial t is `trial(plan.seed + t)`. A
// trial's exception, or a worker that cannot start, is rethrown once every started worker has
// joined (a joinable thread destroyed would terminate the process before main reports it).
template <typename Trial>
auto runTrials(const Plan& plan, Trial trial, const Spawn& spawn = startThread) {
    std::vector<decltype(trial(std::uint64_t{}))> results(plan.trials);
    std::exception_ptr failure;
    std::mutex failure_lock;
    std::vector<std::thread> workers;
    try {
        // Room for every worker first: a push that reallocates could throw with a joinable thread
        // in hand, and destroying it would terminate the process (Codex P3 on #109).
        workers.reserve(plan.jobs);
        for (std::uint64_t j = 0; j < plan.jobs; ++j)
            workers.push_back(spawn([&, j] {
                try {
                    for (std::uint64_t t = j; t < plan.trials; t += plan.jobs)
                        results[t] = trial(plan.seed + t);
                } catch (...) {
                    const std::scoped_lock lock(failure_lock);
                    failure = std::current_exception();
                }
            }));
    } catch (...) {
        const std::scoped_lock lock(failure_lock);
        failure = std::current_exception();
    }
    for (std::thread& worker : workers)
        worker.join();
    if (failure) std::rethrow_exception(failure);
    return results;
}

}  // namespace ultra::ackprobe

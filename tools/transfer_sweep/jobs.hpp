#pragma once

// Each transfer owns both stations and its simulated air. Only the seed index
// crosses workers. The caller reduces results in seed order after the join.

#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstddef>
#include <exception>
#include <mutex>
#include <thread>
#include <vector>

namespace ultra::sweep {

inline constexpr std::size_t kMaxJobs = 64;  // transfer_sweep command line limit

// Share the host with other builds. hardware_concurrency can report zero.
inline std::size_t defaultJobs(unsigned cores = std::thread::hardware_concurrency()) {
    return std::clamp<std::size_t>(cores / 2, 1, kMaxJobs);
}

// The caller validates the job count. A worker failure stops distribution.
// A thread creation failure must also join the workers already started.
template <typename Trial>
void runSeeds(std::size_t count, std::size_t jobs, const Trial& trial) {
    assert(jobs > 0 && jobs <= kMaxJobs);
    std::atomic<std::size_t> next{0};
    std::mutex failure_mutex;
    std::exception_ptr failure;
    const auto work = [&] {
        try {
            for (std::size_t i = next++; i < count; i = next++)
                trial(i);
        } catch (...) {
            next = count;
            const std::scoped_lock lock(failure_mutex);
            if (!failure) failure = std::current_exception();
        }
    };
    const std::size_t workers = std::min(jobs, count);
    std::vector<std::thread> threads;
    threads.reserve(workers);
    try {
        for (std::size_t i = 0; i < workers; ++i)
            threads.emplace_back(work);
    } catch (...) {
        next = count;
        for (auto& thread : threads)
            thread.join();
        throw;
    }
    for (auto& thread : threads)
        thread.join();
    if (failure) std::rethrow_exception(failure);
}

}  // namespace ultra::sweep

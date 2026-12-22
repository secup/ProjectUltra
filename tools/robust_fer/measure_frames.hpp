#pragma once

// DATA and control frames use the same scheduling and deterministic seed order.

#include <atomic>
#include <cstdint>
#include <exception>
#include <mutex>
#include <utility>
#include <vector>

#include "sweep_common/workers.hpp"

namespace ultra::robustfer {

template <typename Runner, typename Setup>
auto measureFrames(const Setup& setup, std::uint64_t frames, std::uint64_t seed,
                   std::uint64_t jobs) {
    using Result = decltype(std::declval<const Runner&>().run(seed));
    std::atomic<std::uint64_t> next{0};
    std::mutex mutex;
    std::vector<Result> results(frames);
    std::exception_ptr failure;
    const auto worker = [&] {
        try {
            const Runner runner(setup);
            for (std::uint64_t f = next++; f < frames; f = next++) {
                Result result = runner.run(seed + f);
                const std::scoped_lock lock(mutex);
                results[f] = std::move(result);
            }
        } catch (...) {
            const std::scoped_lock lock(mutex);
            if (!failure) failure = std::current_exception();
            next = frames;
        }
    };
    sweep::runWorkers(jobs, worker, [&] { next = frames; });
    if (failure) std::rethrow_exception(failure);
    return results;
}

}  // namespace ultra::robustfer

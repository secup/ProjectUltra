#pragma once

// DATA and control frames use the same scheduling and deterministic seed order.

#include <atomic>
#include <cstdint>
#include <exception>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

namespace ultra::robustfer {

// Room for every worker first, and a worker that fails to start stops the others and joins them
// before it is reported: a joinable thread destroyed while unwinding ends the process. `stop`
// sends every running worker past the last frame.
template <typename Worker, typename Stop>
void runWorkers(std::uint64_t jobs, const Worker& worker, const Stop& stop) {
    std::vector<std::thread> threads;
    threads.reserve(jobs);
    try {
        for (std::uint64_t j = 0; j < jobs; ++j)
            threads.emplace_back(worker);
    } catch (...) {
        stop();
        for (std::thread& thread : threads)
            thread.join();
        throw;
    }
    for (std::thread& thread : threads)
        thread.join();
}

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
    runWorkers(jobs, worker, [&] { next = frames; });
    if (failure) std::rethrow_exception(failure);
    return results;
}

}  // namespace ultra::robustfer

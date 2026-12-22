#pragma once

// Worker threads for the frame probes.

#include <cstdint>
#include <thread>
#include <vector>

namespace ultra::sweep {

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

}  // namespace ultra::sweep

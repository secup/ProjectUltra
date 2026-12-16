#include "robust_fer/measure.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <exception>
#include <mutex>
#include <thread>
#include <vector>

namespace ultra::robustfer {

namespace {

// The nearest-rank `fraction` quantile of the frames' longest pushes, in ms: the smallest push
// that at least `fraction` of the frames do not exceed.
double longestPushQuantileMs(const std::vector<FrameResult>& results, double fraction) {
    if (results.empty()) return 0.0;
    std::vector<double> pushes;
    pushes.reserve(results.size());
    for (const FrameResult& result : results)
        pushes.push_back(1e3 * result.longest_push_s);
    const auto rank =
        static_cast<std::size_t>(std::ceil(fraction * static_cast<double>(pushes.size())));
    const std::size_t index = std::clamp<std::size_t>(rank, 1, pushes.size()) - 1;
    std::ranges::nth_element(pushes, pushes.begin() + static_cast<std::ptrdiff_t>(index));
    return pushes[index];
}

// Each frame's result in frame order, summed once the workers have ended.
Point total(const std::vector<FrameResult>& results) {
    Point point;
    point.frames = results.size();
    point.push_p99_ms = longestPushQuantileMs(results, 0.99);
    point.frame_bits.reserve(results.size());
    point.readings.reserve(results.size());
    double read_sum = 0.0;
    for (const FrameResult& result : results) {
        point.decoded += result.decoded ? 1 : 0;
        point.frame_bits.push_back(result.decoded ? sweep::kFrameDecoded : 0);
        point.readings.push_back(result.reading);
        point.wrong_accepts += static_cast<std::uint64_t>(result.wrong_accepts);
        point.found += result.found ? 1 : 0;
        point.iterations += static_cast<std::uint64_t>(result.iterations);
        read_sum += result.found ? std::pow(10.0, result.snr_read_db / 10.0) : 0.0;
        point.rx_ms += 1e3 * result.rx_s;
        point.push_ms += 1e3 * result.longest_push_s;
        point.push_max_ms = std::max(point.push_max_ms, 1e3 * result.longest_push_s);
    }
    if (point.frames > 0) {
        point.rx_ms /= static_cast<double>(point.frames);
        point.push_ms /= static_cast<double>(point.frames);
    }
    point.snr_read_db =
        point.found == 0 ? 0.0 : 10.0 * std::log10(read_sum / static_cast<double>(point.found));
    return point;
}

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

}  // namespace

Point measure(const FrameSetup& setup, std::uint64_t frames, std::uint64_t seed,
              std::uint64_t jobs) {
    std::atomic<std::uint64_t> next{0};
    std::mutex mutex;
    std::vector<FrameResult> results(frames);
    std::exception_ptr failure;
    const auto worker = [&] {
        try {
            const FrameRunner runner(setup);
            for (std::uint64_t f = next++; f < frames; f = next++) {
                const FrameResult result = runner.run(seed + f);
                const std::scoped_lock lock(mutex);
                results[f] = result;
            }
        } catch (...) {
            const std::scoped_lock lock(mutex);
            if (!failure) failure = std::current_exception();
            next = frames;
        }
    };
    runWorkers(jobs, worker, [&] { next = frames; });
    if (failure) std::rethrow_exception(failure);
    return total(results);
}

}  // namespace ultra::robustfer

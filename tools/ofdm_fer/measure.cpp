#include "ofdm_fer/measure.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "ofdm_fer/frame.hpp"

namespace ultra::ofdmfer {

namespace {

// Each frame's readings, in frame order: summed after the workers end, the same for any jobs.
struct PerFrame {
    std::vector<double> rise;
    std::vector<double> es_n0;
    std::vector<double> evm;
};

void record(std::uint64_t f, const FrameResult& result, Point& point, PerFrame& per_frame) {
    point.decoded += result.decoded ? 1 : 0;
    point.iterations += static_cast<std::uint64_t>(result.iterations);
    point.residual_read += result.residual_read ? 1 : 0;
    point.partial += result.residual_read && result.uncovered > 0 ? 1 : 0;
    per_frame.rise[f] = result.residual_read ? result.residual_rise_db : 0.0;
    per_frame.es_n0[f] = result.es_n0_db;
    per_frame.evm[f] = result.evm_db;
    point.frames[f] = static_cast<std::uint8_t>((result.decoded ? kFrameDecoded : 0) |
                                                (result.residual_read ? kFrameResidualRead : 0));
    if (result.reliability) {
        point.reliability.resize(point.frames.size());
        point.reliability[f] = result.reliability;
    }
    if (result.symbol_error.empty()) return;
    point.symbol_error.resize(std::max(point.symbol_error.size(), result.symbol_error.size()), 0.0);
    for (std::size_t s = 0; s < result.symbol_error.size(); ++s)
        point.symbol_error[s] += result.symbol_error[s];
    ++point.profiled;
}

void sumFrames(const PerFrame& per_frame, Point& point) {
    const auto frames = static_cast<double>(per_frame.rise.size());
    for (const double r : per_frame.rise)
        point.rise_db += r;
    for (std::size_t f = 0; f < per_frame.rise.size(); ++f) {
        point.es_n0_db += per_frame.es_n0[f] / frames;
        point.evm_db += per_frame.evm[f] / frames;
    }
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
    Point point;
    point.frames.assign(frames, 0);
    PerFrame per_frame{.rise = std::vector<double>(frames, 0.0),
                       .es_n0 = std::vector<double>(frames, 0.0),
                       .evm = std::vector<double>(frames, 0.0)};
    std::exception_ptr failure;
    const auto worker = [&] {
        try {
            FrameRunner runner(setup);
            for (std::uint64_t f = next++; f < frames; f = next++) {
                const FrameResult result = runner.run(seed + f);
                const std::scoped_lock lock(mutex);
                record(f, result, point, per_frame);
            }
        } catch (...) {
            const std::scoped_lock lock(mutex);
            if (!failure) failure = std::current_exception();
            next = frames;
        }
    };
    runWorkers(jobs, worker, [&] { next = frames; });
    if (failure) std::rethrow_exception(failure);
    sumFrames(per_frame, point);
    return point;
}

// The shortest text that reads back as the same double.
std::string exact(double value) {
    std::array<char, 32> text{};
    const auto result = std::to_chars(text.data(), text.data() + text.size(), value);
    return {text.data(), result.ptr};
}

std::pair<double, double> wilson(std::uint64_t k, std::uint64_t n) {
    constexpr double kZ = 1.959964;
    const double nn = static_cast<double>(n);
    const double p = static_cast<double>(k) / nn;
    const double centre = (p + kZ * kZ / (2.0 * nn)) / (1.0 + kZ * kZ / nn);
    const double half =
        kZ * std::sqrt(p * (1.0 - p) / nn + kZ * kZ / (4.0 * nn * nn)) / (1.0 + kZ * kZ / nn);
    return {std::max(0.0, centre - half), std::min(1.0, centre + half)};
}

}  // namespace ultra::ofdmfer

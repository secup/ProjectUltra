#include "ofdm_fer/measure.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <exception>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "ofdm_fer/frame.hpp"

namespace ultra::ofdmfer {

Point measure(const FrameSetup& setup, std::uint64_t frames, std::uint64_t seed,
              std::uint64_t jobs) {
    std::atomic<std::uint64_t> next{0};
    std::mutex mutex;
    Point point;
    point.frames.assign(frames, 0);
    std::vector<double> rise(frames, 0.0);  // summed in frame order after: the same for any jobs
    std::exception_ptr failure;
    const auto worker = [&] {
        try {
            FrameRunner runner(setup);
            for (std::uint64_t f = next++; f < frames; f = next++) {
                const FrameResult result = runner.run(seed + f);
                const std::scoped_lock lock(mutex);
                point.decoded += result.decoded ? 1 : 0;
                point.iterations += static_cast<std::uint64_t>(result.iterations);
                point.residual_read += result.residual_read ? 1 : 0;
                point.partial += result.residual_read && result.uncovered > 0 ? 1 : 0;
                rise[f] = result.residual_read ? result.residual_rise_db : 0.0;
                point.frames[f] =
                    static_cast<std::uint8_t>((result.decoded ? kFrameDecoded : 0) |
                                              (result.residual_read ? kFrameResidualRead : 0));
            }
        } catch (...) {
            const std::scoped_lock lock(mutex);
            if (!failure) failure = std::current_exception();
            next = frames;
        }
    };
    // Room for every worker first, and a worker that fails to start stops the others and joins
    // them before it is reported: a joinable thread destroyed while unwinding ends the process.
    std::vector<std::thread> threads;
    threads.reserve(jobs);
    try {
        for (std::uint64_t j = 0; j < jobs; ++j)
            threads.emplace_back(worker);
    } catch (...) {
        next = frames;
        for (std::thread& thread : threads)
            thread.join();
        throw;
    }
    for (std::thread& thread : threads)
        thread.join();
    if (failure) std::rethrow_exception(failure);
    for (const double r : rise)
        point.rise_db += r;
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

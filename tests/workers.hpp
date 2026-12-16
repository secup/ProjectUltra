// A test's parallel work on a bounded pool: ctest reserves the job's processors (the module's
// isolated job, ULTRA_TEST_WORKERS in tests/CMakeLists.txt), so a threaded test never runs more
// busy threads than the scheduler left it. One thread per job oversubscribed the machine under
// `ctest -j N`: thirty clip measurements per geometry beside the other jobs' N - 1 stretched
// single-threaded tests run beside them about 25-fold.

#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <thread>
#include <vector>

#ifndef ULTRA_TEST_WORKERS
#define ULTRA_TEST_WORKERS 1
#endif

namespace ultra::test {

// The processors ctest reserves for the module's isolated job.
inline constexpr std::size_t kTestWorkers = ULTRA_TEST_WORKERS;

// Joins every started thread when it leaves scope, an exception included (std::thread, not
// jthread: Apple's libc++ has no jthread).
class Joined {
   public:
    explicit Joined(std::vector<std::thread>& pool) : pool_(pool) {}
    Joined(const Joined&) = delete;
    Joined& operator=(const Joined&) = delete;
    ~Joined() {
        for (std::thread& t : pool_)
            t.join();
    }

   private:
    std::vector<std::thread>& pool_;
};

// Runs job(i) for every i in [0, count) on at most kTestWorkers threads, the caller's among them
// (and no more than the machine has), each taking the next index; returns once all are done. A
// thread that fails to start leaves the started ones to finish the jobs, joined, then throws.
template <typename Job>
void parallelFor(std::size_t count, Job job) {
    const std::size_t cores = std::max<std::size_t>(std::thread::hardware_concurrency(), 1);
    const std::size_t workers = std::min({kTestWorkers, cores, count});
    std::atomic<std::size_t> next{0};
    const auto work = [&] {
        for (std::size_t i = next.fetch_add(1); i < count; i = next.fetch_add(1))
            job(i);
    };
    std::vector<std::thread> pool;
    pool.reserve(workers > 1 ? workers - 1 : 0);
    const Joined joined(pool);
    for (std::size_t w = 1; w < workers; ++w)
        pool.emplace_back(work);
    work();
}

}  // namespace ultra::test

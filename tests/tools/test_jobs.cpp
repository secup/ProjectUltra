#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include "check.hpp"
#include "transfer_sweep/calls.hpp"
#include "transfer_sweep/jobs.hpp"

namespace ultra::sweep {

ULTRA_TEST(wholeCallSeedsKeepTheReservedBlockUntouched) {
    constexpr auto kLast = std::numeric_limits<std::uint64_t>::max();
    CHECK(validCallSeeds(53401, 400));
    CHECK(validCallSeeds(0, 5));
    CHECK(!validCallSeeds(0, 0));
    CHECK(!validCallSeeds(1001, 4));
    CHECK(validCallSeeds(54196, 5));
    CHECK(!validCallSeeds(54197, 5));
    CHECK(!validCallSeeds(54201, 5));
    CHECK(!validCallSeeds(54000, 2000));
    CHECK(!validCallSeeds(55400, 5));
    CHECK(validCallSeeds(55401, 5));
    CHECK(validCallSeeds(kLast - 4, 5));
    CHECK(!validCallSeeds(kLast - 3, 5));
}

ULTRA_TEST(theCallSweepLeavesHalfTheHostAvailable) {
    CHECK(defaultJobs(0) == 1);
    CHECK(defaultJobs(1) == 1);
    CHECK(defaultJobs(7) == 3);
    CHECK(defaultJobs(16) == 8);
    CHECK(defaultJobs(256) == kMaxJobs);
}

ULTRA_TEST(eachSeedRunsExactlyOnceRegardlessOfJobs) {
    for (const unsigned jobs : {1U, 2U, 7U}) {
        std::array<std::atomic<unsigned>, 5> visits{};
        runSeeds(visits.size(), jobs, [&](std::size_t i) { ++visits.at(i); });
        for (const auto& visit : visits)
            CHECK(visit == 1);
    }
}

ULTRA_TEST(workerErrorsReachTheCallerAfterTheJoin) {
    std::atomic<int> working{0};
    bool caught = false;
    try {
        runSeeds(5, 2, [&](std::size_t i) {
            if (i == 1) throw std::runtime_error("trial");
            ++working;
            --working;
        });
    } catch (const std::runtime_error&) {
        caught = true;
    }
    CHECK(caught);
    CHECK(working == 0);
}

}  // namespace ultra::sweep

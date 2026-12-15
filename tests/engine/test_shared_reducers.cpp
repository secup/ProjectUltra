// The OFDM DATA reducers are one immutable set per process (docs/design/engine.md, The DATA
// readings): every station borrows the same, and sharing them changes nothing on the air.

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <thread>
#include <type_traits>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_reducers.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "link/file_stream.hpp"
#include "phy/ofdm.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

// No station can hold a set of its own: the only one is shared()'s.
static_assert(!std::is_default_constructible_v<DataReducers>);
static_assert(!std::is_copy_constructible_v<DataReducers>);
static_assert(!std::is_move_constructible_v<DataReducers>);

namespace {

// FNV-1a over a station's air, sample bits as written.
std::uint64_t hashOf(const std::vector<float>& air) {
    std::uint64_t hash = 14695981039346656037ULL;
    for (const float sample : air) {
        std::uint32_t bits = 0;
        static_assert(sizeof bits == sizeof sample);
        std::memcpy(&bits, &sample, sizeof bits);
        for (int byte = 0; byte < 4; ++byte) {
            hash ^= (bits >> (8 * byte)) & 0xFFU;
            hash *= 1099511628211ULL;
        }
    }
    return hash;
}

}  // namespace

// Threads racing to the first call all get the one set, and so do the stations built after: a
// station's construction builds none of its own.
ULTRA_TEST(everyStationBorrowsTheProcesssOneSetOfReducers) {
    constexpr int kThreads = 8;
    std::vector<const DataReducers*> seen(kThreads, nullptr);
    std::atomic<bool> go{false};
    std::vector<std::thread> threads;
    threads.reserve(kThreads);
    for (int i = 0; i < kThreads; ++i)
        threads.emplace_back([&, i] {
            while (!go.load())
                std::this_thread::yield();
            seen[static_cast<std::size_t>(i)] = &DataReducers::shared();
        });
    go.store(true);
    for (std::thread& thread : threads)
        thread.join();
    const DataReducers& shared = DataReducers::shared();
    for (const DataReducers* each : seen)
        CHECK(each == &shared);
    const rx::DataReducer* wide = shared.reducerFor(phy::kWideOfdm);
    const rx::DataReducer* narrow = shared.reducerFor(phy::kNarrowOfdm);
    CHECK(wide != nullptr && narrow != nullptr && wide != narrow);
    {
        const StationCore a(ofdmSettingsFor("VE2ABC", 1, RungCode{5}));
        const StationCore b(ofdmSettingsFor("W1AW", 2, RungCode{5}));
        CHECK(&DataReducers::shared() == &shared);
    }
    // Still there, unchanged, once both stations are gone.
    CHECK(DataReducers::shared().reducerFor(phy::kWideOfdm) == wide);
}

// A clean two-burst OFDM call, twice in one process: the same air both times, and its hash (printed
// for the A/B against a build where each station built its own set).
ULTRA_TEST(aCleanOfdmCallsAirIsTheSameWithTheSharedReducers) {
    constexpr RungCode kRung{5};
    const std::size_t payload = wire::dataCapacityBytes(wire::contentBytes(dataBlockBytes(kRung)));
    const std::vector<std::uint8_t> file = fileOf(payload * 20 - link::kFileHeaderBytes, 5);
    std::vector<std::uint64_t> hashes;
    for (int pass = 0; pass < 2; ++pass) {
        Station a(ofdmSettingsFor("VE2ABC", 1, kRung));
        Station b(ofdmSettingsFor("W1AW", 2, kRung));
        CHECK(a.core.sendFile(file) && a.core.call(callsignOf("W1AW")));
        CHECK(run(a, b, 300.0, 0.014) > 0.0);
        CHECK(b.saw(StationEventKind::FileReceived));
        hashes.push_back(hashOf(a.air) ^ (hashOf(b.air) * 31));
        std::printf("pass %d: air hash %016llx\n", pass,
                    static_cast<unsigned long long>(hashes.back()));
    }
    CHECK(hashes[0] == hashes[1]);
}

}  // namespace ultra::engine

#pragma once

// A call that opens on the top robust rung, its traces kept whole: what the recovery and the
// crossing tests share.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/arq_limits.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "engine/call_trace.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "link/arq.hpp"
#include "link/file_stream.hpp"

namespace ultra::engine::robust_call {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

inline constexpr RungCode kTop{3};

// Per turn, the burst, verdict and recut plus a member and acknowledgement per slot.
inline constexpr std::size_t kRecords = kMaxSends * (3 + 2 * link::kMaxWindow);

inline StationSettings robustSettings(const char* call, std::uint64_t seed) {
    StationSettings s = settingsFor(call, seed);
    s.data_rung = kTop;
    s.trace_capacity = kRecords;
    return s;
}

inline std::vector<CallTrace> records(Station& station) {
    CHECK(!station.core.traceOverflowed());
    std::vector<CallTrace> all(kRecords);
    all.resize(station.core.takeTraces(all));
    return all;
}

inline void checkFile(Station& a, Station& b, const std::vector<std::uint8_t>& file,
                      const std::vector<CallTrace>& received) {
    CHECK(a.failed_why.empty() && b.failed_why.empty());
    CHECK(a.saw(StationEventKind::Disconnected) && b.saw(StationEventKind::Disconnected));
    CHECK(a.core.settled() && b.core.settled());
    CHECK(a.count(StationEventKind::FileSent) == 1);
    CHECK(b.count(StationEventKind::FileReceived) == 1);
    std::size_t next = 0;
    for (const auto& r : received) {
        if (r.kind != TraceKind::Covered) continue;
        CHECK(r.offset == next && r.length > 0);
        next += r.length;
    }
    CHECK(next == file.size() + link::kFileHeaderBytes);
    std::vector<std::uint8_t> bytes;
    CHECK(b.core.takeFile(bytes) && bytes == file);
    CHECK(!b.core.takeFile(bytes));
}

}  // namespace ultra::engine::robust_call

#pragma once

#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "base/sample_time.hpp"
#include "engine/call_trace.hpp"
#include "engine/station_core.hpp"
#include "transfer_sweep/burst_alignment.hpp"

namespace ultra::sweep {

// Station events retain their own timestamps and poll order. The independent
// trace streams use sender turns on A and closed bursts on B.
struct Record {
    SampleTime at;
    char station;
    std::string_view event;
    std::optional<SampleTime> chirp_at;
    bool reread_attempted = false;
    bool reread_accepted = false;  // rx acceptance, before the station parses the member
};

struct CallLog {
    std::vector<Record> events;
    std::vector<engine::CallTrace> sender;
    std::vector<engine::CallTrace> receiver;
    BurstAlignment clock{};
};

struct TraceSummary {
    std::string sent_rungs;
    std::size_t acknowledged;
    std::size_t covered;
    // Count only settled bursts, including their repeated members.
    std::size_t reread = 0;
    std::size_t rescued = 0;
};

Record observe(const engine::StationEvent& event, char station, SampleTime input_latency);

// A missing result means the trace was inconsistent or could not be written.
// A file interval is half-open, after removing the stream header.
std::optional<TraceSummary> writeRecords(std::ostream& out, const CallLog& log,
                                         std::size_t file_bytes);

}  // namespace ultra::sweep

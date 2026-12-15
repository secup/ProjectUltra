#pragma once

#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <span>
#include <string>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/call_trace.hpp"
#include "engine/station_core.hpp"
#include "transfer_sweep/burst_alignment.hpp"

namespace ultra::sweep {

// Offline call records. A missing rung or epoch is unknown. An ACK request
// with no requested change carries kNoRung explicitly.
enum class Observation : std::uint8_t {
    Calling,
    Connected,
    CallFailed,
    Disconnected,
    Sent,
    Decoded,
    Failed,
    Descriptor,
    LostDescriptor,
    FileSent,
    FileReceived,
    TransferFailed,
    Answered,
    Missed,
    Rejected,
    Late,
    DataSent,
    AckSent,
    Recut,
    Covered
};

struct Record {
    SampleTime at;
    char station;
    Observation kind;
    RungCode rung = kNoRung;
    int epoch = -1;
    std::size_t offset = 0;
    std::size_t length = 0;
};

struct CallLog {
    std::vector<Record> events;
    std::vector<engine::CallTrace> sender;
    std::vector<engine::CallTrace> receiver;
    BurstAlignment clock{};
};

Record observe(const engine::StationEvent& event, char station);

// One count per DATA key-down. Missing transmission metadata stays missing.
std::string rungHistogram(std::span<const Record> records);

// Records are in poll order. Each timestamp is on the indicated station's
// clock. Covered stream ranges become disjoint, half-open file intervals.
bool writeRecords(std::ostream& output, std::span<const Record> records, std::size_t file_bytes);

}  // namespace ultra::sweep

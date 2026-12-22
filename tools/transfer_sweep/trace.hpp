#pragma once

#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/call_trace.hpp"
#include "engine/station_core.hpp"
#include "session/call_types.hpp"
#include "transfer_sweep/accounting.hpp"

namespace ultra::sweep {

// The caller's effective selection when the answerer picks, and the first DATA
// key-down it actually reported. Either can be absent at the timeout. Then how many of its
// DATA key-downs after the first went behind the short chirp, from its call trace.
struct CallStart {
    RungCode picked_rung = kNoRung;
    RungCode first_sent_rung = kNoRung;
    std::size_t later_short_bursts = 0;
};

CallStart callStart(RungCode initial, std::span<const engine::StationEvent> caller,
                    std::span<const engine::CallTrace> caller_trace);

// A station's control key-downs from its call trace (KeyedSpan, Control), in order.
std::vector<engine::CallTrace> controlSpans(std::span<const engine::CallTrace> traces);

// Where the station's first `control` frame started on the air: the first sample of the traced
// key-down whose frames end where that frame's ControlSent says; 0 if it never keyed one.
SampleTime keyDownStart(std::span<const engine::StationEvent> events,
                        std::span<const engine::CallTrace> control_spans,
                        session::ControlJob control);

// Verify the sender's DATA reports against its events before attributing rung changes.
std::string checkedPath(std::span<const engine::CallTrace> sender,
                        std::span<const engine::StationEvent> events);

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
    Covered,
    ControlSent,
    PeerIdentified,
    RenderLate,
    DutyExceeded,
    DutyCleared,
    KeyDownTooLong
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

Record observe(const engine::StationEvent& event, char station);

// When a connected sender's transfer began, on its clock: its Connected (`connected_at`, negative:
// never), or its first DATA key-down where a first burst went out before that.
std::optional<SampleTime> transferStart(SampleTime connected_at,
                                        std::span<const engine::CallTrace> sender);

// One count per DATA key-down. Missing transmission metadata stays missing.
std::string rungHistogram(std::span<const Record> records);

// The receiver's rate climbs over one call (rate.md, Evidence required for S5), from its settled
// bursts in order (engine::TraceKind::Settled): each at its descriptor's rung, else the rung its
// members were read at; a burst with neither is left out. A climb is a burst at a higher rung than
// the burst before it, a drop one at a lower. A run (a rung's bursts in a row) serves the encoded
// body bytes its bursts newly delivered (Covered, through one FileCoverage for the call, excluding
// the callsign, file header and any range repeated after a re-cut) over the time from its first
// settled burst to the next run's. A climb fails when the next move drops from its rung and its run
// served less than the run it left: it did not pay, and cost the bytes its run fell short of the
// left run's rate. Only a climb with a next run can be judged; the call's last cannot. A repeated
// climb goes back to a rung where one failed. These are what the bound and C_retry answer to.
struct Climbs {
    int climbs = 0;
    int judged = 0;  // climbs with a next run
    int failed = 0;
    int repeated = 0;
    int drops = 0;
    double failed_cost = 0.0;  // encoded body bytes the failed climbs fell short
    double repeat_cost = 0.0;  // the part of failed_cost that failed repeats cost
    std::string path;          // each rung's run of bursts in order, "4x3 5x2 6x1"; blank if none
};

// None when a Covered range is not the file's stream (a fault, as writeRecords').
std::optional<Climbs> climbsOf(std::span<const engine::CallTrace> receiver, StreamLayout stream);

// Records are in poll order. Each timestamp is on the indicated station's
// clock. Covered stream ranges become disjoint, half-open encoded body intervals.
bool writeRecords(std::ostream& output, std::span<const Record> records, StreamLayout stream);

}  // namespace ultra::sweep

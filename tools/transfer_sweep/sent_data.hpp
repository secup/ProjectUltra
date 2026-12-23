#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

#include "engine/call_trace.hpp"
#include "transfer_sweep/accounting.hpp"

namespace ultra::sweep {

// One whole call in file direction. Keep positions on their original clocks until comparing ends.
struct StationTrace {
    std::span<const engine::CallTrace> records;
    double clock_ppm = 0.0;
};

// The callee's PeerIdentified, on its card.
struct CallerProof {
    SampleTime at;
    bool by_connect;  // a decoded Connect named the caller (caller_proof.hpp), not DATA's item
};

struct AuditCall {
    StationTrace sender;
    StationTrace receiver;
    StreamLayout stream;
    double elapsed_s;
    std::optional<CallerProof> identified{};
    Band band = Band::Wide;
};

// Each end must account for the whole encoded stream by the delivery verdict.
bool completeDelivery(const AuditCall& call);

struct SentMember {
    std::size_t burst;   // DataKeyDown index in sender.records
    std::size_t record;  // Member index there
    SampleTime begin;    // the frame on the sending card, without filter tails
    SampleTime end;
    bool duplicate;  // all stream bytes acknowledged before the burst started
};

// A stop can leave the last played member incomplete and later slots silent.
// All of them still reserve sequence numbers for the next burst.
struct PlannedMember {
    std::size_t burst;
    std::size_t record;
    SampleTime end;  // end of this member or the stop, whichever comes first
    bool started;
};

struct SentData {
    std::vector<PlannedMember> planned;  // ACK history, including unplayed slots
    std::vector<SentMember> members;     // complete frames through the verdict, repeats included
    std::size_t capacity_bytes = 0;
    bool over_capacity = false;
    bool over_shannon = false;
};

// Use ceilingsOf for this seed after any slow fade has been drawn. Delivered means the whole
// file verified and acknowledged. Neither a shorter failed call nor a partial file earns bits.
SentData sentData(const AuditCall& call, bool delivered, const Ceilings& limits);

}  // namespace ultra::sweep

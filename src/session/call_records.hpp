#pragma once

// What CallControl keeps of its jobs and of the calls waiting for the operator.

#include <cstdint>
#include <optional>

#include "base/band.hpp"
#include "base/sample_time.hpp"
#include "link/turn_timing.hpp"
#include "session/call_types.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::session {

// A job on the queue, still revocable.
struct QueuedJob {
    ControlJob kind;
    std::uint32_t exchange;
    tx::TxJob job;
    std::optional<wire::ControlCode> code;
    wire::StationHash to;
    bool teardown = false;  // a Disconnect or a closing Ident: survives its exchange's end
    std::optional<wire::Callsign> peer{};  // of a job that ends a call, if its callsign is known
    // A Disconnect that answers a Grant: should it miss its place, nothing keys before.
    SampleTime clear_at = 0;
    // A closing Ident that the peer, still in the call, may answer with its own.
    bool answerable = false;
    std::optional<wire::TurnOver> word{};  // a TurnOver's
    bool lone = false;  // a closing Ident no station keeps a place for: it listens first
};

// A job handed to the transmitter, its report still to come.
struct TakenJob {
    ControlJob kind;
    std::uint32_t exchange;
    std::optional<wire::Callsign> peer;  // as QueuedJob's
    Band band;                // it went out on: its reply comes there, whatever call follows
    bool answered = false;    // no reply to wait for: it came first, or a crossed call has none
    SampleTime clear_at = 0;  // as QueuedJob's, and the next
    bool answerable = false;
    std::optional<link::GrantTiming> grant{};  // a Grant's: the air it promises
};

// Incoming calls (call_incoming.cpp): a station whose Connects wait for the operator.
struct WaitingCall {
    IncomingCall call;
    std::uint16_t seq;
    SampleTime heard_at;  // its latest Connect's start
    SampleTime until;     // no Connect starting by then: it stopped calling
    enum class Verdict : std::uint8_t { None, Accepted, Refused } verdict = Verdict::None;
    bool isCall(std::uint16_t s, Band band) const { return seq == s && call.band == band; }
};

// The first and last start of the next Connect of a caller whose last one ended unanswered at
// `heard_end` (CallControl::timeOut): its back-off counts from `held` if later, and it may key
// late.
struct NextConnect {
    SampleTime first;
    SampleTime last;
};

// The Ident a station may still send after a Disconnect or a closing Ident, and by when it is over.
struct ReturnIdent {
    std::optional<wire::Callsign> from;  // unknown: no Connect ends the wait
    SampleTime until = 0;
};

// Where a short call stands (none: the full exchange, or no call).
enum class ShortStep : std::uint8_t { None, Calling, Requesting, Bursting, Answering, Accepting };

}  // namespace ultra::session

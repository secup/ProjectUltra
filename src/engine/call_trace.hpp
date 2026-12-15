#pragma once

// The call trace (docs/design/engine.md, The call trace): what each call did, one value record per
// event, for tools that score whole calls. An observer only: nothing in the station reads it, and
// with it off (StationSettings::trace_capacity 0) nothing is recorded.

#include <cstdint>
#include <limits>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "wire/ack_word.hpp"

namespace ultra::engine {

enum class TraceKind : std::uint8_t {
    // The sender (A).
    DataKeyDown,     // a DATA burst left the air: turn, chirp_at, at (its frames' end), rung, epoch
                     // transmitted, count (its slots), descriptor
    Member,          // one slot of that burst: turn, slot, seq, offset, length, repeat
    AckDisposition,  // the one verdict on that burst's ACK window: turn, at, disposition, word
    LateAck,         // a decoded word for no open window (a duplicate, another window's): at
    Acknowledged,    // a stream interval newly acknowledged at the ACK's acceptance: turn, offset,
                     // length
    Recut,           // a rung move tried: turn, requested, accepted, rung and epoch after it
    // The receiver (B).
    Settled,  // a burst closed, its descriptor lost or not: rx_burst, chirp_at, read_rung,
              // rung and epoch (the descriptor's, else unset), decoded, failed
    AckSent,  // an ACK left the air: rx_burst, at (its end), word
    Covered,  // a stream interval ARQ delivered: rx_burst, offset, length
    // A harness's scripted wish, after the Settled of the burst that decided it: rx_burst, seq
    // (its settled_burst), requested (its rung), scripted (what became of it).
    Scripted,
};

enum class TraceScripted : std::uint8_t {
    None,
    Taken,    // it became the outstanding command, on this burst's ACK
    Ignored,  // link ignored it (a command out, a provisional rung, or the rung held)
    Carried,  // this burst settled at its rung: the sender moved
    Retired,  // dropped uncarried: this burst's decoded descriptor settled another rung
};

enum class TraceDisposition : std::uint8_t {
    None,
    Applied,     // usable: its mask counted, its command obeyed or none asked
    OwnRung,     // usable, commanding the sender's own rung: counted as unheard
    Unusable,    // decoded, refused (wire, or ArqSender: another epoch, a mask past the span)
    Unobeyable,  // decoded, commanding a rung this call cannot take
    Missed,      // nothing decoded in the window
    Closed,      // the receiver's Close: the transfer ended
    Expired,     // decoded past the link-lost deadline: the transfer ended
    Pending,     // undecided when the trace was finished (finishTrace)
};

inline constexpr SampleTime kTraceUnsetTime = std::numeric_limits<SampleTime>::min();
inline constexpr std::uint8_t kTraceUnsetEpoch = 0xFF;

// Every field is always present; one a kind does not set keeps its default (unset).
struct CallTrace {
    TraceKind kind = TraceKind::DataKeyDown;
    std::uint32_t call = 0;  // the call's generation
    // When this station recorded it, on its clock: a key-down's frames' end (DataKeyDown, Member,
    // AckSent), else the control step that decided it (the time of the station's own event).
    SampleTime at = 0;
    std::uint32_t turn = 0;      // the sender's turn: one per DATA key-down reported
    std::uint32_t rx_burst = 0;  // the receiver's burst: one per burst closed
    // The anchor's first chirp sample on the air: the sender's key-down, or the receiver's sync
    // less its input latency.
    SampleTime chirp_at = kTraceUnsetTime;
    RungCode rung = kNoRung;
    RungCode read_rung = kNoRung;  // Settled: the rung the members were read at
    RungCode requested = kNoRung;  // Recut: the rung asked for
    std::uint8_t epoch = kTraceUnsetEpoch;
    bool flag = false;  // Member: a repeat; DataKeyDown: a descriptor; Recut: accepted
    std::uint16_t slot = 0;
    std::uint16_t count = 0;   // DataKeyDown: slots; Settled: members decoded
    std::uint16_t failed = 0;  // Settled: members not decoded
    std::uint32_t seq = 0;     // Member: unwrapped from the transfer's first frame
    std::uint32_t offset = 0;  // stream-relative (the 8-byte header at 0..7)
    std::uint32_t length = 0;
    TraceDisposition disposition = TraceDisposition::None;
    TraceScripted scripted = TraceScripted::None;
    bool word_set = false;
    wire::AckWord word{};
};

}  // namespace ultra::engine

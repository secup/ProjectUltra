#pragma once

// The call trace (docs/design/engine.md, The call trace): what each call did, one value record per
// event, for tools that score whole calls. An observer only: nothing in the station reads it, and
// with it off (StationSettings::trace_capacity 0) nothing is recorded.

#include <cstdint>
#include <limits>
#include <optional>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/scripted_outcome.hpp"
#include "link/turns.hpp"
#include "phy/ofdm_evidence.hpp"
#include "sync/chirp.hpp"
#include "wire/ack_word.hpp"

namespace ultra::engine {

enum class TraceKind : std::uint8_t {
    // The sender (A).
    DataKeyDown,     // a DATA burst left the air: turn, chirp_at, at (its frames' end), rung, epoch
                     // transmitted, count (its slots), descriptor, anchor
    Member,          // one slot of that burst: turn, slot, seq, offset, length, repeat
    AckDisposition,  // the one verdict on that burst's ACK window: turn, at, disposition, word
    LateAck,         // a decoded word for no open window (a duplicate, another window's): at
    Acknowledged,    // a stream interval newly acknowledged at the ACK's acceptance: turn, offset,
                     // length
    Recut,           // a rung move tried: turn, cause, requested, accepted, rung and epoch after it
    // The receiver (B).
    Settled,  // a burst closed, its descriptor lost or not: rx_burst, chirp_at, read_rung,
              // rung and epoch (the descriptor's, else unset), decoded, failed
    AckSent,  // an ACK left the air: rx_burst, at (its end), word
    Covered,  // a stream interval ARQ delivered: rx_burst, offset, length
    // A harness's scripted wish, after the Settled of the burst that decided it: rx_burst, seq
    // (its settled_burst), requested (its rung), scripted (what became of it).
    Scripted,
    // A frame ARQ newly held, in order or ahead of a gap, before the event's Covered: rx_burst,
    // epoch, seq (as on the wire), offset, length. An ACK claims it once its next or its
    // mask reaches it; what an ACK claims is true iff every byte it covers was accepted before the
    // ACK keyed. A staged frame (an epoch not yet adopted) is accepted at its adoption.
    Accepted,
    // One DATA member as the receiver read it, before the event's Accepted: rx_burst, slot (among
    // the burst's members), read; epoch and seq (wire) when decoded.
    MemberRead,
    // Either end. Every key-down this station's radio sent, at its report, before the other
    // records the report makes: key (control, DATA or ACK), begin and at, its frames' span on
    // the air [frame_start, frame_end) on this station's clock (the KeyDownReport's). A control
    // key-down before a call is recorded under call 0.
    KeyedSpan,
};

enum class TraceKey : std::uint8_t { None, Control, Data, Ack };

enum class TraceRead : std::uint8_t {
    None,
    Failed,   // nothing decoded
    Decoded,  // decoded and parsed: ARQ held it, or already had it
    Refused,  // FEC-decoded, wire would not parse it: a stale or foreign frame, or a bug
};

enum class TraceDisposition : std::uint8_t {
    None,
    Applied,    // usable: its mask counted, its command obeyed or none asked
    OwnRung,    // usable, commanding the sender's own rung: counted as unheard
    Unusable,   // decoded, refused (wire, or ArqSender: another epoch, a mask past the span)
    Missed,     // nothing decoded in the window
    Closed,     // the receiver's Close: the transfer ended
    Expired,    // decoded past the link-lost deadline: the transfer ended
    Pending,    // undecided when the trace was finished (finishTrace)
    Cancelled,  // the call ended before the sender could decide its turn
};

// Why an OFDM burst carried its anchor or went without it (link.md, The anchor).
enum class TraceAnchor : std::uint8_t {
    None,        // not an OFDM burst
    Kept,        // the answer to the burst before it was not applied, or did not say optional
    BelowFloor,  // it said optional, but the rung's operating SNR is under the station's floor
    Late,        // it said optional, but the burst could start after the receiver stops searching
    Omitted,     // no anchor: the descriptor first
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
    // The anchor's first chirp sample on the air (a burst without one: its descriptor's first
    // sample): the sender's key-down, or the receiver's sync less its input latency.
    SampleTime chirp_at = kTraceUnsetTime;
    RungCode rung = kNoRung;
    RungCode read_rung = kNoRung;            // Settled: the rung the members were read at
    RungCode requested = kNoRung;            // Recut: the rung asked for
    std::optional<link::MoveCause> cause{};  // Recut: why
    std::uint8_t epoch = kTraceUnsetEpoch;
    bool flag = false;  // Member: a repeat; DataKeyDown: a descriptor; Recut: accepted
    std::uint16_t slot = 0;
    std::uint16_t count = 0;   // DataKeyDown: slots; Settled: members decoded
    std::uint16_t failed = 0;  // Settled: members not decoded
    // Member: unwrapped from the transfer's first frame; Accepted: wire; DataKeyDown: the call's,
    // which a first burst's has before any Connected event.
    std::uint32_t seq = 0;
    std::uint32_t offset = 0;  // stream-relative (the 8-byte header at 0..7)
    std::uint32_t length = 0;
    TraceDisposition disposition = TraceDisposition::None;
    TraceAnchor anchor = TraceAnchor::None;  // DataKeyDown
    // DataKeyDown: its chirp's length as keyed (an OFDM anchor's, kept; a robust head's), what
    // places its members (dataBurstSamples); never inferred from where the audio ended.
    sync::ChirpLength chirp = sync::ChirpLength::Full;
    std::optional<ScriptedOutcome> scripted;  // a scripted wish's
    TraceRead read = TraceRead::None;         // MemberRead
    bool alone = false;                       // MemberRead: decoded from its own soft bits
    phy::MemberInformation information{};     // MemberRead: an OFDM member's reading
    TraceKey key = TraceKey::None;            // KeyedSpan
    SampleTime begin = kTraceUnsetTime;       // KeyedSpan: its frames' first sample on the air
    // KeyedSpan: where its producer scheduled that sample (audio::KeyDownReport::scheduled_start);
    // begin less it is the late key, Playout keying a key-down handed over late.
    SampleTime scheduled = kTraceUnsetTime;
    bool word_set = false;
    wire::AckWord word{};
};

}  // namespace ultra::engine

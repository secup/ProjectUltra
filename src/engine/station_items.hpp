#pragma once

// What passes between a station's threads and waits in its queues (station_impl.hpp): the
// receiver's results, the key-downs handed to Playout and the operator's commands.

#include <cstdint>
#include <limits>
#include <optional>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/data_receiver.hpp"
#include "engine/data_sender.hpp"
#include "engine/receiver_request.hpp"
#include "link/file_stream.hpp"
#include "link/queued_content.hpp"
#include "rx/ack_receiver.hpp"
#include "rx/channel_sense.hpp"
#include "rx/decode_work.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "wire/ack_word.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

// A receiver result for control: a frame's event, or the receiver's progress after a push (air
// time) and the stream it has consumed. `at` is when control may see it, in period-END
// coordinates: Inline stamps it its decode after its period's end (Impl::hold), and the callback
// that starts at t (its input period [t, t + P) already buffered, the card's contract) delivers
// what is stamped at or before t + P. Control then decides at that callback's start, t.
struct RxItem {
    std::optional<rx::RxEvent> event = std::nullopt;
    std::optional<rx::AckEvent> ack = std::nullopt;  // an ACK window's outcome
    SampleTime decided_through = 0;
    SampleTime at = 0;
    // The progress item's alone: queued after its push's events, it proves they all reached
    // control.
    SampleTime consumed = 0;
    // The ACK event's: the turn of the window it answers (the window the receiver side held when
    // it came, or a window installed too late, as a miss).
    std::uint32_t ack_turn = 0;
    // The progress item's: its push's decode work (rx::RobustReceiver::work), and whether a frame
    // was under way behind it.
    rx::DecodeWork work{};
    bool receiving = false;
    rx::ChannelReading channel{};  // and the sensor's reading at its end,
    SampleTime sensed_from = 0;    // which rests on what was on the air from here on
};

// A key-down handed to Playout, in order: whose report it is. A data or ACK key-down of another
// generation than the call's drains without effect.
struct KeyedJob {
    enum class Kind : std::uint8_t { Control, Data, Ack };
    Kind kind = Kind::Control;
    std::uint32_t generation = 0;
    // An ACK's, for the call trace: the word keyed and the burst it answers.
    wire::AckWord word{};
    std::uint32_t rx_burst = 0;
    std::optional<session::ControlJobInfo> control = std::nullopt;  // a control job's kind, code
    std::uint32_t data_frames = 0;  // a data job's DATA frames (its descriptor apart)
    RungCode rung = kNoRung;        // a data job's rung
    // Only a traced DATA job that outlives its sender needs a copy of the plan.
    std::optional<DataSender::SentBurst> retired = std::nullopt;
    std::optional<HeardChirp> named_from = std::nullopt;  // an ACK's (AckJob::named_from)
};

// Whether two acceptances are the same session's: the kind and peer, and while FromPeer the
// call's seq too (a renewed call keeps both of the others).
bool sameAcceptance(const AcceptanceRequest& a, const AcceptanceRequest& b);

// An operator command, carried out in the order given.
struct Command {
    enum class Kind : std::uint8_t {
        Call,
        HangUp,
        Abort,
        CallAnyway,
        FrequencyChanged,
        SendOwedIdent,
        TakeCalls,
        AcceptCall,
        RefuseCall,
        SendFile,
        QueueItem,
        DropItems
    };
    Kind kind = Kind::HangUp;
    wire::Callsign to{};      // Call, QueueItem, DropItems, AcceptCall or RefuseCall: the station
    link::FileStream file{};  // prepared content
    session::Answering answering = session::Answering::Off;  // TakeCalls
    std::uint16_t seq = 0;                                   // AcceptCall or RefuseCall: the call's
    Band band = Band::Wide;                                  // and its band
    std::uint32_t dial = 0;                                  // Call: the frontend's number
    bool keep_open = false;                                  // and whether the turn passes
    std::uint32_t cut = 0;                                   // Abort: Playout's number
};

struct PeerQueue {
    wire::Callsign peer;
    link::ContentQueue items;
};

// A held Disconnect's time until the engine sets it: never, in any call's span. Jobs queued
// behind it wait too.
inline constexpr SampleTime kHeldJob = std::numeric_limits<SampleTime>::max() / 4;

// The accepted dial's batch: its callsign's first `items` queued, taken only as the caller's setup
// installs the sender. A dial that ends first leaves them queued, in order. A sender of first
// bursts leaves `batch` here until it is answered, for the Connect that may follow.
struct Dialled {
    wire::Callsign peer;
    std::size_t items = 0;
    std::optional<link::PreparedBatch> batch = std::nullopt;
    std::uint32_t number = 0;  // the frontend's
};

}  // namespace ultra::engine

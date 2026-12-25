#pragma once

// What a listener tells of the calls between other stations (docs/design/monitor.md): events in
// air time, and a record of each call.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "link/file_stream.hpp"
#include "link/item_search.hpp"
#include "rx/channel_sense.hpp"
#include "wire/ack_word.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/station.hpp"

namespace ultra::monitor {

using CallNumber = std::uint32_t;  // from 1, in the order the calls were first heard
inline constexpr CallNumber kNoCall = 0;

struct ControlHeard {
    wire::ControlFrame frame;
};
// A burst's head: what follows it.
struct BurstHeard {
    RungCode rung;
    std::uint8_t members;
};
struct DataHeard {
    wire::DataHeader header;
    std::uint16_t turn;  // of its call; 0 is the caller's first
    std::size_t bytes;
    // None for one received before its key was known, and opened by it now.
    std::optional<RungCode> rung;
    // It brought no new byte: a resend of what was read, or the copy that fills a short tail.
    bool again;
};
// A frame or member that was not read; `rung` where it was a burst's DATA.
struct Unread {
    std::optional<RungCode> rung;
};
struct AckHeard {
    wire::AckWord word;
};
// An item whose own checksum is right. Not `described`: what stands before it was missed, and with
// it perhaps its name and type.
struct ItemRead {
    link::DeliveredItem item;
    std::uint16_t turn;
    bool described;
};
// The name and type of an item of the same call, sender and turn told undescribed before.
struct ItemDescribed {
    link::DescribedItem what;
    std::uint16_t turn;
};

// A signal the frequency's sensor heard for longer than any part of a call goes without a frame,
// and nothing of it was read: another mode, a voice, or a call too weak.
struct NotReadable {
    SampleTime start;
    SampleTime samples;
    std::optional<rx::HeardSignal> signal;  // the latest sign of it
};

enum class CallEnd : std::uint8_t {
    Disconnected,  // its Disconnect was heard
    Closed,        // the receiving station closed it in its ACK
    Refused,
    Lost,  // nothing of it for as long as a station of the call would wait
};
struct CallEnded {
    CallEnd how;
};

// A call given up for lost goes on: what was told as call `was`, which is none, is this one's.
struct CallResumed {
    CallNumber was;
};

// What a sender sent in one turn, as far as it was heard.
struct StreamRecord {
    wire::StationHash from;
    std::uint16_t turn;  // 0 is the caller's first (link.md, Turn hand-over)
    std::size_t held = 0;
    std::size_t holes = 0;               // in front of and between the bytes held
    std::optional<std::size_t> total{};  // where the call announced it
    std::size_t items = 0;               // read whole

    // Every byte announced is held; false also where nothing was announced.
    bool whole() const { return total && held >= *total; }
};

// What is on the air at this moment.
struct OnAir {
    bool reading = false;  // a frame is under way
    rx::ChannelReading channel{};
    SampleTime unread_for = 0;  // how long a signal has gone on that cannot be read; 0: none
};

struct Heard {
    SampleTime at;  // its transmission's first sample in the stream
    Band band;
    CallNumber call = kNoCall;
    // Both kNoStation where nothing names them.
    wire::StationHash from = wire::kNoStation;
    wire::StationHash to = wire::kNoStation;
    // A checksum vouches for it. Otherwise a call request read without its key: likely right.
    bool proven = false;
    double snr_db;  // PEP over the noise in 3 kHz; NaN where not measured
    double cfo_hz;  // the sender's signal arrives this far up
    std::variant<ControlHeard, BurstHeard, DataHeard, Unread, AckHeard, ItemRead, ItemDescribed,
                 CallEnded, CallResumed, NotReadable>
        what;
};

struct CallRecord {
    CallNumber number;
    Band band;
    // The caller is a guess until `seq` is known: the first sender heard.
    wire::StationHash caller;
    wire::StationHash callee;
    std::optional<std::uint16_t> seq{};
    std::optional<wire::Callsign> caller_sign{};  // each proven by a checksum
    std::optional<wire::Callsign> callee_sign{};
    SampleTime first;
    SampleTime last;
    // DATA frames that brought bytes not read before, so each frame once, however often it was
    // sent.
    std::size_t frames_read = 0;
    // Members of its bursts not read; a copy or a resend may have brought their bytes since.
    std::size_t frames_missed = 0;
    std::size_t acks = 0;
    std::vector<StreamRecord> streams{};  // one a turn that sent anything heard
    std::optional<CallEnd> end{};
};

}  // namespace ultra::monitor

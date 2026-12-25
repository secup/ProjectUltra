#pragma once

// What a listener tells of the calls between other stations (docs/design/monitor.md): events in
// air time, and a record of each call.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <variant>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "link/file_stream.hpp"
#include "wire/ack_word.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/station.hpp"

namespace ultra::monitor {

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
    std::size_t bytes;
    bool late;  // read before its key was known, opened by it now
};
// A frame or member that was not read; `rung` where it was a burst's DATA.
struct Unread {
    std::optional<RungCode> rung;
};
struct AckHeard {
    wire::AckWord word;
};
// An item whose own checksum is right.
struct ItemRead {
    link::DeliveredItem item;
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

using CallNumber = std::uint32_t;  // from 1, in the order the calls were first heard
inline constexpr CallNumber kNoCall = 0;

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
    std::variant<ControlHeard, BurstHeard, DataHeard, Unread, AckHeard, ItemRead, CallEnded> what;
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
    std::size_t frames_read = 0;  // DATA, copies included
    std::size_t frames_missed = 0;
    std::size_t acks = 0;
    std::uint32_t bytes_held = 0;                // of the caller's stream
    std::optional<std::uint32_t> bytes_total{};  // where it was announced
    std::optional<CallEnd> end{};
};

}  // namespace ultra::monitor

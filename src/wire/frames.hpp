#pragma once

// Every frame's content, in one place. A frame's content is packed into an information block
// (info_block.hpp) and coded by fec; nothing else in the modem reads or writes frame bytes.
//
// Three shapes, sized to the codes that carry them:
// - a short control frame, 16 content bytes: one LDPC R1/4 codeword (162 information bits);
// - a long control frame, 36 content bytes: two LDPC R1/4 codewords or one R1/2 (324 bits), for
//   the frames that carry a callsign's text;
// - a data frame: a 6-byte header and payload, one turbo codeword of the session's size.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

inline constexpr std::size_t kShortContentBytes = 16;
inline constexpr std::size_t kLongContentBytes = 36;
inline constexpr std::size_t kDataHeaderBytes = 6;

enum class FrameKind : std::uint8_t {
    Connect,      // long: a call to a station
    ConnectAck,   // long: the call accepted, with the session's waveform and rung
    ConnectNak,   // short: the call refused
    Ident,        // long: station identification
    ModeChange,   // short: a new waveform or rung for the session
    Disconnect,   // short
    Ack,          // short: a selective acknowledgement of data frames
    TurnOver,     // short: the sender yields the channel
    TurnRequest,  // short: the receiver asks for the channel
    FileCancel,   // short
    Descriptor,   // short, anonymous: the burst that follows
};

// A rung on the wire: 0 is no rung, 1..31 index the rung catalog (shared with phy, fec and rate;
// it maps a code to waveform, modulation, code rate and codewords).
struct RungCode {
    std::uint8_t value;
    friend bool operator==(RungCode, RungCode) = default;
};

// A short control frame: version and kind, seq, both stations, then 6 bytes of the kind's own
// fields (docs/design/wire.md lists each kind's).
struct ControlFrame {
    FrameKind kind;
    std::uint16_t seq;
    StationHash from;
    StationHash to;
    std::array<std::uint8_t, 6> args;
};

// A long control frame: the short frame's first 10 bytes (version and kind, seq, both stations),
// the sender's callsign text, then 16 bytes of the kind's own fields.
struct LongFrame {
    FrameKind kind;
    std::uint16_t seq;
    StationHash from;
    StationHash to;
    std::array<char, kMaxCallsignChars> callsign;
    std::array<std::uint8_t, 16> args;
};

// The burst a descriptor announces. Anonymous (from = to = kNoStation): a listener decodes it
// knowing nothing of the session, and its fixed fields are known bits a weak decode may pin.
struct Descriptor {
    std::uint8_t frames;          // data frames in the burst, 1..16
    std::uint8_t codewords;       // codewords' worth of air bits per frame
    RungCode rung;                // the burst's rung
    std::uint8_t flags;           // descriptor flags (docs/design/wire.md)
    std::uint16_t window_anchor;  // the sender's ARQ window base and move epoch
};

// A data frame's header: its sequence number, its place in its burst and its payload length.
struct DataHeader {
    std::uint8_t flags;
    std::uint16_t seq;
    std::uint8_t index;    // 0..15, its position in the burst
    std::uint8_t count;    // 1..16, the burst's frames
    std::uint16_t length;  // payload bytes
};

// Packing and parsing. A parse returns empty on any field out of range (a decoded block whose
// content is not a frame of this version).
void packControl(const ControlFrame& frame, std::span<std::uint8_t, kShortContentBytes> out);
std::optional<ControlFrame> parseControl(std::span<const std::uint8_t, kShortContentBytes> in);
void packLong(const LongFrame& frame, std::span<std::uint8_t, kLongContentBytes> out);
std::optional<LongFrame> parseLong(std::span<const std::uint8_t, kLongContentBytes> in);
ControlFrame descriptorFrame(const Descriptor& descriptor);
std::optional<Descriptor> parseDescriptor(const ControlFrame& frame);
void packDataHeader(const DataHeader& header, std::span<std::uint8_t, kDataHeaderBytes> out);
std::optional<DataHeader> parseDataHeader(std::span<const std::uint8_t, kDataHeaderBytes> in);

// The payload bytes a data frame of `info_bytes` carries.
constexpr std::size_t dataPayloadBytes(std::size_t info_bytes) {
    return contentBytes(info_bytes) - kDataHeaderBytes;
}

}  // namespace ultra::wire

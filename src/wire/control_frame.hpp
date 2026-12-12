#pragma once

// Every control frame, as typed fields: nothing outside wire reads or writes a frame's bytes. A
// control frame's content is 16 bytes (one LDPC R1/4 codeword with its CRC) or, for the three
// kinds that carry a callsign, 36 bytes (two R1/4 codewords or one R1/2). Byte layouts are in
// docs/design/wire.md.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <variant>

#include "wire/rung_code.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

inline constexpr std::size_t kShortContentBytes = 16;
inline constexpr std::size_t kLongContentBytes = 36;

// The channel as the answering station measured it.
enum class ChannelVerdict : std::uint8_t { Unmeasured, Flat, Fading, FastFading };

enum class RefusalReason : std::uint8_t { Busy, NoCommonWaveform, NotListening };

enum class ModeChangeReason : std::uint8_t { ChannelImproved, ChannelDegraded, Operator };

// A call. Long frame.
struct Connect {
    Callsign caller;
    std::uint8_t waveform_mask;     // bit w: the caller receives waveform w of the rung catalog
    RungCode forced_rung;           // kNoRung: the answering station picks
    std::uint8_t forced_codewords;  // 0: the answering station picks
    std::uint16_t tx_release_ms;    // the caller's key-up to audio delay, 0..2550, 10 ms steps
};

// The call accepted. Long frame.
struct ConnectAck {
    Callsign answerer;
    RungCode rung;
    std::uint8_t codewords;
    float selection_snr_db;  // -20..43.75, 0.25 dB steps
    ChannelVerdict channel;
    std::uint16_t tx_release_ms;
};

// Station identification. Long frame.
struct Ident {
    Callsign station;
};

struct ConnectNak {
    RefusalReason reason;
};

struct ModeChange {
    RungCode rung;
    std::uint8_t codewords;
    float snr_db;
    ModeChangeReason reason;
};

// A selective acknowledgement of data frames.
struct Ack {
    std::uint16_t window_base;    // the first sequence number not yet received
    std::uint16_t received_mask;  // bit i: window_base + 1 + i received
    std::uint8_t move_epoch;      // 0..3
};

struct Disconnect {};
struct TurnOver {};
struct TurnRequest {};
struct FileCancel {};

// The burst that follows: its fields let a receiver slice and decode the burst's frames.
struct Descriptor {
    std::uint8_t frames;     // 1..16
    std::uint8_t codewords;  // codewords' worth of air bits per frame
    RungCode rung;
    bool full_anchor;           // the burst starts with a full chirp anchor
    std::uint16_t window_base;  // the sender's ARQ window base, mod 8192
    std::uint8_t move_epoch;    // 0..3
};

using FrameBody = std::variant<Connect, ConnectAck, Ident, ConnectNak, ModeChange, Ack, Disconnect,
                               TurnOver, TurnRequest, FileCancel, Descriptor>;

struct ControlFrame {
    std::uint16_t seq;
    StationHash from;
    StationHash to;
    FrameBody body;
};

// kShortContentBytes or kLongContentBytes: the content size of a frame with this body.
std::size_t controlContentBytes(const FrameBody& body);

// Writes a frame's content (out.size() == controlContentBytes(frame.body)). Field values out of
// range are a caller error, checked by assertion.
void packControl(const ControlFrame& frame, std::span<std::uint8_t> out);

// A frame from 16 or 36 decoded content bytes; empty when any field is out of range or the size
// does not match the kind.
std::optional<ControlFrame> parseControl(std::span<const std::uint8_t> in);

}  // namespace ultra::wire

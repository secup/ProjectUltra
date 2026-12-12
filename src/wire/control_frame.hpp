#pragma once

// Every control frame, as typed fields: nothing outside wire reads or writes a frame's bytes. A
// control frame's content is 16 bytes (with its CRC, a 160-bit turbo block in 648 air bits) or,
// for the three kinds that carry a callsign, 36 bytes (a 320-bit block in 648 or 1296 air bits).
// Byte layouts are in docs/design/wire.md.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <variant>

#include "base/rung.hpp"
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
    // How long after its frames' last sample on the air the caller hears again (PTT tail, the
    // radio's release or VOX hang, T/R recovery): 0..2550, rounded up to 10 ms. A reply starts
    // no earlier.
    std::uint16_t deaf_after_ms;
};

// The call accepted. Long frame.
struct ConnectAck {
    Callsign answerer;
    RungCode rung;
    std::uint8_t codewords;
    float selection_snr_db;  // -20..43.75, 0.25 dB steps
    ChannelVerdict channel;
    std::uint16_t deaf_after_ms;  // the answerer's, as Connect's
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

using FrameBody = std::variant<Connect, ConnectAck, Ident, ConnectNak, ModeChange, Disconnect,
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

// A frame from 16 or 36 decoded content bytes; empty when any field is out of range, an unused
// byte or bit is set, the size does not match the kind, a long frame's callsign does not hash to
// its `from`, or a descriptor's seq is not 0. A rung or codeword count wire can carry may still be
// one the session cannot use: rate and link judge that, never wire.
std::optional<ControlFrame> parseControl(std::span<const std::uint8_t> in);

// The SNR scale of ConnectAck and ModeChange: (dB + 20) x 4 in a byte. A value beyond the scale
// is sent as its end.
inline constexpr float kMinFrameSnrDb = -20.0F;
inline constexpr float kMaxFrameSnrDb = 43.75F;

// The check of a station that is in no session: whether a candidate block is a Connect addressed
// to it. `me` must point to the station's own hash, never a reserved one. The key is the pair key
// of the Connect's own claimed sender (bytes 3-5) and this station; the CRC then confirms the
// sender, and the whole Connect must parse, its callsign hashing to that sender. Its signature fits
// fec's InfoCheck, with `me` (a const StationHash*) as the context.
bool firstContactAccepts(std::span<const std::uint8_t> block, const void* me);

}  // namespace ultra::wire

#pragma once

// Every control frame, as typed fields: nothing outside wire reads or writes a frame's bytes. A
// control frame's content is 16 bytes (with its CRC, a 160-bit block) or, for the three
// kinds carrying a callsign, 36 bytes (320 bits). On spread the full exchange uses 672
// and 1344 air bits respectively. The two short-call kinds require a separate code.
// Byte layouts are in docs/design/wire.md.

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <variant>

#include "base/rung.hpp"
#include "wire/continued_stream.hpp"
#include "wire/field_widths.hpp"
#include "wire/info_block.hpp"
#include "wire/station.hpp"

namespace ultra::wire {

inline constexpr std::size_t kShortContentBytes = 16;
inline constexpr std::size_t kLongContentBytes = 36;
// A control frame's info block: its content and the CRC.
inline constexpr std::size_t kShortBlockBytes = kShortContentBytes + kCrcBytes;
inline constexpr std::size_t kLongBlockBytes = kLongContentBytes + kCrcBytes;

// The channel as the answering station measured it.
enum class ChannelVerdict : std::uint8_t { Unmeasured, Flat, Fading, FastFading };

enum class RefusalReason : std::uint8_t { Busy, NoCommonWaveform, NotListening };

enum class ModeChangeReason : std::uint8_t { ChannelImproved, ChannelDegraded, Operator };

// Both call requests announce the compressed stream's bytes, headers included (link.md, The
// first rung). Zero means unknown. A stream at or beyond the field's limit announces that limit.
constexpr std::uint16_t announcedPayloadBytes(std::size_t stream_bytes) {
    constexpr auto kLimit = std::numeric_limits<std::uint16_t>::max();
    return stream_bytes > kLimit ? kLimit : static_cast<std::uint16_t>(stream_bytes);
}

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
    std::uint16_t payload_bytes = 0;  // announcedPayloadBytes
    // The stream begins with the caller's callsign item: a first burst (CallBurst) went before
    // this Connect, at its seq, and the stream is that burst's.
    bool callsign_item = false;
    // Its content goes on with an interrupted stream: then no callsign item.
    std::optional<ContinuedStream> continued{};
};

// The call accepted. Long frame.
struct ConnectAck {
    Callsign answerer;
    RungCode rung;
    std::uint8_t codewords;
    float selection_snr_db;  // -20..43.75, 0.25 dB steps
    ChannelVerdict channel;
    std::uint16_t deaf_after_ms;  // the answerer's, as Connect's
    // Where the Connect's stream goes on: the first byte the answerer lacks. 0: it holds none.
    std::uint32_t continue_at = 0;
};

// Station identification, "<station> TO <peer>": both callsigns, so a station hearing it names
// the call's two ends. Long frame, sealed under publicKey() so any station opens it. `peer` is
// empty only when the station has not heard its peer's callsign (a short call's callee before
// the caller's Ident): the field is then zero.
struct Ident {
    Callsign station;
    std::optional<Callsign> peer;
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

// Grant: the station it goes to has turn `turn`, for one bounded span. Empty: the answer of a
// granted station with nothing to send, which echoes turn and attempt and gives nothing.
enum class TurnWord : std::uint8_t { Grant, Empty };

// The turn hand-over (link.md, Turn hand-over). The call's first transfer is turn 0, which no
// frame names.
struct TurnOver {
    TurnWord word;
    std::uint16_t turn;    // from 1
    std::uint8_t attempt;  // of this turn's grant, from 1
    RungCode rung;         // the peer's next first burst goes at it: a DATA rung of the catalog
    std::uint16_t deaf_after_ms;
};

struct TurnRequest {};
struct FileCancel {};

// The most members a burst announces, a Descriptor or a CallBurst.
inline constexpr std::uint8_t kMaxDescriptorFrames = 16;

// The burst that follows: its fields let a receiver slice and decode the burst's frames.
struct Descriptor {
    std::uint8_t frames;     // 1..16
    std::uint8_t codewords;  // codewords' worth of air bits per frame
    RungCode rung;
    bool full_anchor;           // the burst starts with a full chirp anchor
    std::uint16_t window_base;  // the sender's ARQ window base, mod 8192
    std::uint8_t move_epoch;    // 0..3
};

// The answer signature selects the code for ShortConnect. Its answer_code selects
// the code for ShortConnectAck. These choices are independent of the DATA rung.
enum class ControlCode : std::uint8_t { Bits224 = 1, Bits336 = 2 };

// The 256 tick values fit 16 classes when each nonzero class spans kDeafClassTicks ticks. Round up
// so the class never promises an earlier reply.
constexpr std::uint8_t deafAfterClass(std::uint8_t ticks) {
    return static_cast<std::uint8_t>((ticks + kDeafClassTicks - 1) / kDeafClassTicks);
}

struct ShortConnect {
    std::uint8_t waveform_mask;
    RungCode forced_rung;
    std::uint8_t forced_codewords;
    std::uint16_t deaf_after_ms;
    ControlCode answer_code;          // the reply's code
    std::uint16_t payload_bytes = 0;  // announcedPayloadBytes
    // Names the reply's chirp Short (byte 13 bit 7; a request: wire.md, Chirp length requests).
    bool reply_short = false;
};

struct ShortConnectAck {
    RungCode rung;  // a DATA rung from the catalog
    std::uint8_t codewords;
    float selection_snr_db;
    ChannelVerdict channel;
    std::uint16_t deaf_after_ms;
    // Names the first DATA burst's anchor Short (byte 9 bit 7, above the rung's five bits).
    bool data_short = false;
};

// A caller's first burst, sent on the answer signature alone (session.md, A short call): in its
// descriptor's place, what frame 3 would have told the callee and what a descriptor tells a
// receiver. The burst starts the stream behind an anchor: window base and move epoch are 0.
struct CallBurst {
    std::uint8_t frames;  // 1..16
    RungCode rung;        // an OFDM DATA rung from the catalog
    std::uint16_t deaf_after_ms;
    std::uint16_t payload_bytes;  // announcedPayloadBytes
};

using FrameBody =
    std::variant<Connect, ConnectAck, Ident, ConnectNak, ModeChange, Disconnect, TurnOver,
                 TurnRequest, FileCancel, Descriptor, ShortConnect, ShortConnectAck, CallBurst>;

inline bool isShortCall(const FrameBody& body) {
    return std::holds_alternative<ShortConnect>(body) ||
           std::holds_alternative<ShortConnectAck>(body);
}

// The kinds that head an OFDM burst, in its descriptor's place: no robust control frame.
inline bool headsBurst(const FrameBody& body) {
    return std::holds_alternative<Descriptor>(body) || std::holds_alternative<CallBurst>(body);
}

struct ControlFrame {
    std::uint16_t seq;
    StationHash from;
    StationHash to;
    FrameBody body;
};

// The two short-call kinds require distinct unicast stations and assigned choices. Both the parser
// and the transmitter check these fields.
bool validShortCall(const ControlFrame& frame);
// The same of a CallBurst: distinct unicast stations, 1..16 members, an OFDM rung.
bool validCallBurst(const ControlFrame& frame);
// The same of a TurnOver: distinct unicast stations, a turn, an attempt, a catalog rung.
bool validTurnOver(const ControlFrame& frame);
// The check of these that the frame's kind has; true for every other kind.
bool validCallFrame(const ControlFrame& frame);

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

// The key a call's control frame from `frame.from` to `frame.to` is sealed with: an Ident's is
// publicKey(), every other kind's callPairKey(from, to, callee_key), `callee_key` the callsignKey
// of the station the call is to.
std::uint32_t controlKey(const ControlFrame& frame, std::uint32_t callee_key);

// The frame a decoded info block of a control size holds: its content opened (info_block.hpp) and
// parsed; empty for any other size. Its CRC is the caller's to have checked.
std::optional<ControlFrame> openControl(std::span<const std::uint8_t> info);

// Whether a Connect's or ShortConnect's waveform mask is one a sender could key: a bit per
// `Waveform` and none past the last; bit 0 names no waveform, so it is reserved and refused.
constexpr bool validWaveformMask(std::uint8_t mask) {
    return mask < (1U << kWaveformMaskBits) && (mask & 1U) == 0;
}

// The SNR scale of ConnectAck and ModeChange: (dB + 20) x 4 in a byte. A value beyond the scale
// is sent as its end.
inline constexpr float kMinFrameSnrDb = -20.0F;
inline constexpr float kMaxFrameSnrDb = 43.75F;

// A station as a Connect's check sees it: its hash (never a reserved one) and its callsignKey.
struct CalledStation {
    StationHash me;
    std::uint32_t key;
};

// The check of a station that is in no session: whether a candidate block is a Connect addressed
// to it. The key is the call pair key of the Connect's own claimed sender (bytes 3-5) and this
// station, bound to this station's callsign (callPairKey): the CRC then confirms the sender and
// that the caller called this callsign, not a twin of its hash; the whole Connect must parse, its
// callsign hashing to that sender. Its signature fits fec's InfoCheck, with a const
// CalledStation* as the context.
bool firstContactAccepts(std::span<const std::uint8_t> block, const void* station);

// The CallBurst a decoded descriptor block holds, addressed to `called` and sealed as a Connect is,
// under its own claimed sender's call pair key; nothing: not one. It has no effect, so it may be
// asked of every candidate.
std::optional<ControlFrame> openCallBurst(std::span<const std::uint8_t> block,
                                          const CalledStation& called);

}  // namespace ultra::wire

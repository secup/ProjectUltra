#pragma once

// What CallControl reads and emits (docs/design/session.md): the frames and signatures the station
// heard, its key-downs' reports, its events and jobs, and the data setup a call publishes.

#include <cstdint>
#include <limits>
#include <optional>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "session/control_check.hpp"
#include "sync/chirp.hpp"
#include "wire/ack_word.hpp"
#include "wire/control_frame.hpp"
#include "wire/data_frame.hpp"
#include "wire/reply_timing.hpp"
#include "wire/signature.hpp"
#include "wire/station.hpp"

namespace ultra::session {

// The reply rule's constants are the protocol's (wire/reply_timing.hpp); session's names for them.
inline constexpr SampleTime kReplyGuard = wire::kReplyGuard;
inline constexpr SampleTime kMaxAnswerLateness = wire::kMaxAnswerLateness;
// The longest deaf-after a frame can announce (wire::ControlFrame's deaf_after_ms).
inline constexpr SampleTime kMaxDeafAfter = samplesFromMs(wire::kMaxDeafMs);

// A deaf-after as this station's frames announce it: rounded up to whole wire::kDeafTickMs ticks.
// The peer times its replies from this, so an observer of the air checks them against it.
constexpr SampleTime announcedDeafAfter(SampleTime deaf_after) {
    constexpr SampleTime kTick = samplesFromMs(wire::kDeafTickMs);
    return (deaf_after + kTick - 1) / kTick * kTick;
}

// A control frame the station decoded, parsed: its chirp's start on this station's clock, and its
// length on the air, from the code it decoded at (tx::robustFrameSamples): a frame's end is never
// assumed from its kind.
struct Heard {
    wire::ControlFrame frame;
    Band band;  // its chirp's
    SampleTime start;
    SampleTime samples;
    // Both call lengths use the request's chirp SNR for the first DATA rung. A nonfinite
    // reading leaves the fallback to connectRung.
    double channel_snr_db = -std::numeric_limits<double>::infinity();
    // The bound of the CFO prior this station's receiver reads a Short chirp it names from this
    // frame at (the engine's namedChirpPrior; PeerReading). +inf: none, the Full chirp.
    double prior_bound_hz = std::numeric_limits<double>::infinity();
    // A Connect's: where its content goes on, by what this station kept (wire::ConnectAck's).
    std::uint32_t continue_at = 0;
};

// The one frame 3 that asks a first burst's callee for its answer again: its caller's, of this call
// and stream, begun after everything else heard from it.
struct AwaitedAsk {
    wire::StationHash from;
    std::uint16_t seq;
    std::uint16_t payload_bytes;
    SampleTime after;

    bool isIn(const Heard& heard) const {
        const auto* request = std::get_if<wire::ShortConnect>(&heard.frame.body);
        return request && heard.frame.from == from && heard.frame.seq == seq &&
               request->payload_bytes == payload_bytes && heard.start > after;
    }
};

// A short call's signature the station accepted (rx's event at a signature code, parsed by wire),
// and the code this station names for the peer's next frame: frame 3's on a call, frame 4's on
// an answer (rate's pick from the signature's reading; the engine's).
struct HeardSignature {
    wire::Signature signature;
    Band band;  // its chirp's
    SampleTime start;
    SampleTime samples;
    wire::ControlCode named;
    // Its chirp's channel SNR (rx's FrameEvidence::channel_snr_db) and the bound of the prior a
    // chirp named from it is read at (Heard's): what this station names the peer's next chirp by
    // (PeerReading). Without them, the Full chirp.
    double channel_snr_db = -std::numeric_limits<double>::infinity();
    double prior_bound_hz = std::numeric_limits<double>::infinity();
};

// A new caller's first burst, its header read (rx's DescriptorDecoded with a first_burst id): the
// header's frame, its body a CallBurst, the chirp's start, and the end of its last member.
struct HeardFirstBurst {
    wire::ControlFrame frame;
    SampleTime start;
    SampleTime burst_end;
};

// Where a short caller expects the answer signature: its chirp starting in [from, to], from the
// callee (the receiver pins its hash). From its own frame's end, not the announced deaf-after past
// it: a callee whose sound path is quicker than its settings say answers early, and the signature
// says whose it is.
struct AnswerWindow {
    SampleTime from;
    SampleTime to;
    wire::StationHash callee;
};

// A key-down that left the air (audio::KeyDownReport): its frames' last sample + 1, and when the
// receiver hears again.
struct Sent {
    SampleTime frame_end;
    SampleTime hears_again;
    // Every sample of its frames played: no fault, no stop short. Only a whole frame carrying the
    // callsign identifies the station.
    bool whole = true;
    SampleTime planned_end = 0;  // a peer may time its reply from the whole key-down even if cut
    // Playout never keyed it: past its latest start. The times are where it would have been.
    bool skipped = false;
};

enum class CallState : std::uint8_t { Idle, Calling, Answered, Connected };

// What the station does with a call to it: nothing, tell the operator and answer only once they
// accept (session.md, The operator accepts), or answer at once.
enum class Answering : std::uint8_t { Off, Ask, Automatic };

enum class CallEventKind : std::uint8_t {
    Calling,
    Connected,
    CallFailed,
    Disconnected,
    IncomingCall,  // Answering::Ask: a station calls, once for each Connect heard from it
    // That station no longer waits for an answer here: it stopped calling, accepted or not, the
    // operator refused it, or this station went into another call.
    IncomingGone,
    // This station's own call gave way: it answers the one the peer placed at the same time.
    Yielded,
};

struct IncomingCall {
    wire::Callsign caller;
    Band band;
    double channel_snr_db;  // its Connect's chirp's
    // Its next Connect starts no earlier (this station's clock): an accept given before that
    // Connect has ended answers it.
    SampleTime next_call_at;
};

// Why a CallFailed gave up without a full series of attempts.
enum class CallFailure : std::uint8_t {
    None,           // it did not: no answer, or a call that could not be placed
    FrequencyBusy,  // the frequency stayed in use
    NoAudio,        // nothing was received to judge it by: digital silence
};

struct CallEvent {
    CallEventKind kind;
    wire::StationHash peer;
    // Connected's: the call's setup, the same at both ends. Its Connect's seq, its first DATA
    // rung, and a short call's frame 4 code (empty for the full Connect).
    std::uint16_t seq = 0;
    RungCode first_rung{1};
    std::optional<wire::ControlCode> short_code;
    bool by_burst = false;  // the caller's first burst opened it (session.md, A first burst)
    std::optional<IncomingCall> incoming = std::nullopt;  // IncomingCall's and IncomingGone's
    std::uint32_t dial = 0;  // the number call() was given; 0 for a call that came in
    CallFailure failure = CallFailure::None;  // CallFailed's
};

// The control frames session keys, one job each.
enum class ControlJob : std::uint8_t {
    Connect,
    ConnectAck,
    Disconnect,
    CallSignature,
    AnswerSignature,
    ShortConnect,
    ShortConnectAck,
    Ident,
    TurnOver,
};

// No latest start.
inline constexpr SampleTime kNoLatest = std::numeric_limits<SampleTime>::max();

// How a station ends its call (CallControl::hangUp).
struct CallClose {
    enum class Ending : std::uint8_t {
        Plain,
        // The engine still answers the peer's bursts and holds the Disconnect (retimeDisconnect),
        // whoever has the turn.
        Receiving,
        // The place this station's closing Ident had is over: it stays owed to its next
        // transmission.
        Unnamed,
    };
    Ending ending = Ending::Plain;
    SampleTime start_by = kNoLatest;  // what it leaves queued starts no later
};

// The next job to take (monitoring, sweeps): its kind, the station it goes to (the call's when it
// was queued; an answer signature's is none), and the short code a ShortConnect or
// ShortConnectAck goes at (empty for every other frame: a signature's code is its kind's).
// What a key-down is to the frequency (engine.md, Listening first): in a place another station
// keeps for it; a call's first, or an Ident no station waits for; or a call's again, unanswered.
enum class AirUse : std::uint8_t { Expected, Opens, Repeats };

struct ControlJobInfo {
    ControlJob kind;
    wire::StationHash to;
    std::optional<wire::ControlCode> code;
    AirUse use = AirUse::Expected;
};

// Which end of a transfer this station is. The caller sends the call's first; the roles swap with
// every turn (link.md, Turn hand-over).
enum class DataRole : std::uint8_t { Sender, Receiver };

// The first data rung where neither the operator nor the pick names one: the catalog's most
// robust.
inline constexpr RungCode kFirstDataRung{1};

// The Connect's word on the interrupted stream its content goes on with, and where the answerer
// said it does (0: it holds none of it, and the content starts as any other).
struct Continued {
    std::optional<wire::ContinuedStream> stream{};
    std::uint32_t at = 0;
};

// What the data path needs from the CONNECT exchange (docs/design/engine.md, The call's data
// setup), published once per call before any DATA can come: by the answerer when it takes its
// first ConnectAck (once on the air, the caller may key its first burst as soon as it ends: the
// answerer's Connected, on that key-down's report, is a period or more later), by the caller when
// it accepts the ConnectAck. A take is the irrevocable hand-off to the transmitter: exactly one
// report follows it, in order (nothing revokes a taken job).
struct DataSetup {
    DataRole role;
    wire::StationHash peer;
    std::uint16_t seq;
    // Changes with every exchange: a later setup, or an event of a later call, supersedes this.
    std::uint32_t generation;
    Band band;  // the call's (CallControl::band): every DATA burst and ACK of the call is on it
    RungCode first_rung;
    SampleTime deaf_after;       // this station's, as its frames announced it (whole 10 ms)
    SampleTime peer_deaf_after;  // the peer's, as its latest frame announced it
    // When the peer hears again after its latest frame heard (the caller's first burst keys no
    // earlier), and that frame's chirp start (air time): the engine's CFO snapshot is that frame's
    // - the accepted ConnectAck at the caller, at the answerer the Connect its first committed
    // answer replied to (a later retry does not move it).
    SampleTime peer_free_at;
    SampleTime peer_frame_start;
    // That frame's chirp's channel SNR (Heard's): the caller's reading of the path. Not finite:
    // none.
    double peer_snr_db = -std::numeric_limits<double>::infinity();
    // The call's keys (CallControl::keys): its DATA and ACKs are sealed to the callee's callsign.
    CallKeys keys;
    // This transfer's turn of the call (link.md, Turn hand-over): in its DATA's and ACKs' keys.
    std::uint16_t turn = 0;
    // A short call with content starts the caller's stream with its callsign item on every rung.
    bool callsign_item = false;
    // The request's complete stream count, including any callsign item. Zero means unknown,
    // 65535 means at least that many bytes (wire::announcedPayloadBytes).
    std::uint16_t payload_bytes = 0;
    // The first DATA burst's anchor as the answerer named it (ShortConnectAck::data_short; wire.md,
    // Chirp length requests): Short only on a short call that named it. A request: its resend goes
    // Full, and the answerer's Full detector still runs.
    sync::ChirpLength first_chirp = sync::ChirpLength::Full;
    // The caller's: its first burst opens the call, so until one is answered its head is a
    // CallBurst (wire.md) in the descriptor's place.
    bool by_burst = false;
    // The caller's: a full Connect made the call after unanswered first bursts, so its stream and
    // its seqs start over at a callee that may hold what those bursts carried.
    bool restarts = false;
    Continued continued{};

    // The keys of this transfer's DATA and ACKs from `from` to `to`, its two stations.
    std::uint32_t dataKey(wire::StationHash from, wire::StationHash to) const {
        return wire::dataKey(turnPair(from, to), seq);
    }
    std::uint32_t ackKey(wire::StationHash from, wire::StationHash to) const {
        return wire::ackKey(turnPair(from, to), seq);
    }

   private:
    std::uint32_t turnPair(wire::StationHash from, wire::StationHash to) const {
        return wire::turnPairKey(wire::callPairKey(from, to, keys.callee), turn);
    }
};

}  // namespace ultra::session

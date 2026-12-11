#pragma once
// call_setup.hpp - Layer 8 CallSetup: calling, answering, collisions and the call's cancel
// (docs/ARCHITECTURE_PLAN.md Step 4, Layer 8 card).
//
// A pure state machine. It holds no callbacks, reads no clock and touches no Connection: every
// input is a plain-data event (a call placed, a handshake frame received, the operator's answer,
// a tick on the protocol clock), and every output is a list of plain-data actions the composition
// root (Connection) executes in order. The numbers it needs come through HandshakeTiming; what
// only the moment knows (carrier sense, retry jitter) through Env, read only when acted on; the
// session it does not own comes in as a SessionView with each CONNECT. It logs.
//
// STATE. One struct per lifetime, each replaced by assignment at its boundary, never reset field by
// field:
//   Calling   our outbound call: target, forces, retries, the listen-before-talk hold, the tone
//             CONNECT_ACK wait. Born in placeCall; gone at our session's start, any session end, a
//             collision we yield.
//   Parked    one inbound call waiting for the operator (auto-accept off). Born on its CONNECT; gone
//             when answered, superseded, at any session end, or when its caller falls silent.
//   Answered  the responder's CONNECT_ACK, kept to replay to a duplicate CONNECT until the session
//             confirms. Born in answered(); gone at confirmation or any session end.
//   Cancel    a cancelled call's one DISCONNECT, waiting out the target's answer window and a busy
//             channel. Born in cancel(); gone when keyed, at ABORT, a new call or a new session.
//
// ACCEPT TABLE. Which handshake frame each call phase takes, and what it causes, is decided in one
// place: classifyConnect / classifyConnectReply (the tables in their comments).
//
// The wire is unchanged: every frame built here is byte-identical to the frames Connection built
// before (ARCHITECTURE_PLAN Step 6 is the wire upgrade).

#include "protocol/frame_v2.hpp"
#include "waveform/tone_burst_ack/tone_burst_payload.hpp"

#include <algorithm>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace ultra {
namespace protocol {
namespace call {

// ── inputs ────────────────────────────────────────────────────────────────────

// The derived handshake numbers (Connection builds them from connection_policy; the timing
// foundation replaces their source later, not this interface).
struct HandshakeTiming {
    uint32_t retry_interval_ms = 0;   // between CONNECTs (Connection::connectRetryIntervalMs)
    uint32_t connect_airtime_ms = 0;  // A: the CONNECT's air time (2 codewords)
    uint32_t poll_ms = 0;             // the carrier-sense poll (kCarrierSenseSackCoalesceMs)
    // How late a copy of a CONNECT can still be decoded: the receive ring's span.
    uint32_t stale_copy_window_ms = 0;

    // An answer keyed s ms after the parked CONNECT is heard whole before the caller's earliest
    // retry when A + s + A + (latencies <= A) <= interval: s <= interval - 3A.
    uint32_t parkedAnswerWindowMs() const {
        const uint64_t three = 3ULL * connect_airtime_ms;
        return retry_interval_ms > three ? static_cast<uint32_t>(retry_interval_ms - three) : 0u;
    }
    // The longest a caller stays silent while it still calls: its retry gap with the most jitter
    // (1.5 x interval), one listen-before-talk hold (interval + one poll) and one frame (A).
    uint32_t parkedSilenceLimitMs() const {
        const uint64_t limit = static_cast<uint64_t>(retry_interval_ms) + retry_interval_ms / 2u +
                               retry_interval_ms + poll_ms + connect_airtime_ms;
        return static_cast<uint32_t>(std::min<uint64_t>(limit, 0xFFFFFFFFull));
    }
    // The target's answer to a CONNECT is on the air within 3A of keying it: the CONNECT (A), the
    // CONNECT_ACK frame or tone (at most A), the latencies (one more A).
    uint32_t cancelAnswerWindowMs() const { return 3u * connect_airtime_ms; }
};

// What only the moment knows, read lazily - only when a CONNECT or the cancel is due: the carrier
// sense's answer is a recorded engine input, and the jitter generator is shared with the station's
// other retries, so neither may be read more often than the call acts on it.
struct Env {
    std::function<bool()> channel_busy;                // listen-before-talk (INV-CONNECT-LBT-001)
    std::function<uint32_t(uint32_t span_ms)> jitter;  // uniform 0..span_ms
};

// This station's call settings, read at each event (the host may change them between events).
struct Settings {
    std::string local_call;
    bool answer_calls = true;    // takes unsolicited calls at all (TNC LISTEN)
    bool auto_accept = true;     // answers them without the operator
    int connect_retries = 6;     // CONNECTs per call
    uint8_t mode_capabilities = 0;
    uint8_t preferred_mode = 0;
    uint8_t tx_release_10ms = 0;          // this station's transmit release (INV-TX-RELEASE-001)
    bool hears_connect_ack_tone = false;  // the frontend listens for a tone CONNECT_ACK
    bool call_narrowband = false;         // the call's band (the tone wait listens on it)
};

struct PlaceCall {
    std::string target;  // sanitized and validated by the caller
    Modulation forced_modulation = Modulation::AUTO;
    CodeRate forced_code_rate = CodeRate::AUTO;
};

// The session this station is in, as its owner sees it when a CONNECT arrives.
struct SessionView {
    enum class Phase : uint8_t { None, Session, Closing };  // none / CONNECTED / DISCONNECTING
    Phase phase = Phase::None;
    bool initiator = false;
    bool handshake_confirmed = false;
    std::string peer_call;
    uint32_t peer_hash = 0;  // the hash the session routes by (0 when unknown)
    uint32_t age_ms = 0;     // time since the session began
};

// A received handshake frame: CRC-verified, addressed to this station (or broadcast).
struct RxConnectFrame {
    v2::ConnectFrame frame;
    std::string src_call;  // the callsign the frame or the session resolves, else empty
};

// ── outputs ───────────────────────────────────────────────────────────────────

struct Action {
    enum class Kind : uint8_t {
        Key,                    // transmit `frame`
        KeyConnectAck,          // a CONNECT_ACK replay: `tone` when set (falls back to `frame`)
        ExpectConnectAckTone,   // listen in `domain` for `ms` on the call's band (`narrowband`)
        EndConnectAckToneWait,  // stop listening (domain 0)
        PeerTxRelease,          // the caller's transmit release is `ms` (INV-TX-RELEASE-001)
        ConnectWaveform,        // the modem's connect waveform goes back to MC-DPSK (the call's)
        OutboundCallStart,      // the modem's per-call state starts afresh
        IncomingCall,           // the operator's prompt shows `text` (empty: it goes away)
        Answer,                 // answer `rx` now: pick, CONNECT_ACK (then answered()), session up
        CallConnected,          // the CONNECT_ACK in `rx` opens our call's session
        CallEnded,              // our call is over without a session: `text`; `failed` counts it
        CallYielded,            // our call gave way to our target's own (a collision we lose)
        EndSession,             // the current session ends (`text`); `rx` is then classified anew
                                // against the idle station (PeerCalledAgain)
        HalfOpenPeerHeard,      // our session's initiator still calls: the half-open clock restarts
    };
    Kind kind = Kind::Key;
    Bytes frame;
    std::optional<waveform::tone_burst_ack::ToneBurstAckPayload> tone;
    uint16_t domain = 0;
    bool narrowband = false;
    uint32_t ms = 0;
    std::string text;
    bool failed = false;
    std::optional<RxConnectFrame> rx;
};
using Actions = std::vector<Action>;

// ── the accept table ──────────────────────────────────────────────────────────

// Where this station stands for a call.
enum class CallPhase : uint8_t {
    Idle,             // no session, no call out
    Calling,          // our CONNECT is out (or held by listen-before-talk)
    SessionHalfOpen,  // we answered; the initiator has not been heard since
    Session,          // a session we placed, or whose handshake confirmed
    Closing,          // our close is out (DISCONNECTING)
};

// Who sent a handshake frame, relative to this station.
enum class Sender : uint8_t {
    Target,       // the station our call is out to
    SessionPeer,  // the station of our session
    Other,
};

enum class ConnectVerdict : uint8_t {
    NotTakingCalls,   // idle with answer_calls off: nothing keyed, as an absent station
    Admit,            // a new call: answered (auto-accept) or parked for the operator
    CollisionTheirs,  // our target calls us too and its call wins the tie-break: ours yields, theirs is answered
    CollisionOurs,    // ... and ours wins: ignored, our retries go on
    NakNoCallsign,    // our target calls us too without a callsign to break the tie: refused
    NakSameCallsign,  // ... with our own callsign: refused
    NakBusy,          // refused busy (CONNECT_NAK by its hash)
    ReplayAck,        // our half-open session's initiator still calls: it lacks our CONNECT_ACK
    SameTransmission, // a second copy of the CONNECT already replayed to: nothing
    PeerCalledAgain,  // our session peer calls past the stale-copy window: ours ends, and the
                      // CONNECT is classified again against the idle station (the Idle row)
};

// The CONNECT accept table. Row = phase, column = sender ("-": cannot occur):
//
//   phase \ sender   Target                      SessionPeer                     Other
//   Idle             -                           -                               Admit | NotTakingCalls
//   Calling          CollisionTheirs | Ours |    -                               NakBusy
//                    NakNoCallsign | NakSame
//   SessionHalfOpen  -                           ReplayAck | SameTransmission*   NakBusy
//   Session          -                           PeerCalledAgain (past the       NakBusy
//                                                stale-copy window) | NakBusy**
//   Closing          -                           NakBusy                         NakBusy
//
// INV-CALL-COLLISION-001 (Calling), INV-PEER-RECALL-001 (Session), the half-open replay rule.
// *  SameTransmission: within half a retry interval of the last replay (one reception delivered
//    twice by two decoders); a replay needs the CONNECT_ACK copy (answered()), else NakBusy.
// ** Inside the window it is the session's own CONNECT decoded late; it is refused busy as before
//    this module (a candidate behaviour slice: a NAK keyed into a live session only costs air).
// A peer-close grace never reaches this table: a CONNECT ends that grace first (session dispatch).
struct ConnectFacts {
    CallPhase phase = CallPhase::Idle;
    Sender sender = Sender::Other;
    bool answer_calls = true;
    bool src_has_callsign = false;
    int tie_break = 0;  // sign of compare(local_call, src_call): < 0 ours wins, > 0 theirs, 0 same
    bool past_stale_window = false;
    bool have_ack_copy = false;
    bool replayed_within_half_interval = false;
};
ConnectVerdict classifyConnect(const ConnectFacts& f);

// The replies: CONNECT_ACK (frame or tone word) and CONNECT_NAK answer only a call that is out.
//
//   phase \ sender   Target   SessionPeer   Other
//   Calling          Take     -             Take*
//   any other        Ignore   Ignore        Ignore
//
// * As before this module: a reply addressed to us is taken from any sender while we call (a
//   candidate behaviour slice: only our target answers our call).
enum class ReplyVerdict : uint8_t { Take, Ignore };
ReplyVerdict classifyConnectReply(CallPhase phase, Sender sender);

const char* toString(ConnectVerdict v);

// ── the machine ───────────────────────────────────────────────────────────────

class CallSetup {
public:
    // Our call (the caller checked the station is idle). Reads nothing from the moment: the first
    // CONNECT is due at once, and the caller's next tick (tick(0) right after) keys it once
    // listen-before-talk reads the channel clear (INV-CONNECT-LBT-001).
    Actions placeCall(const PlaceCall& call);
    // The host hangs up while we call: the call ends at once (CallEnded "Cancelled"); a CONNECT that
    // reached the transmitter is followed by one DISCONNECT to the target (INV-CALL-CANCEL-001).
    Actions cancel(const Settings& s, const HandshakeTiming& t);
    // ABORT: a held cancel DISCONNECT is never keyed.
    void dropCancel() { cancel_ = Cancel{}; }

    // A CONNECT addressed to this station (or broadcast).
    Actions onConnect(const RxConnectFrame& rx, const SessionView& session, const Settings& s,
                      const HandshakeTiming& t);
    // A CONNECT_ACK (frame, or the tone word as its frame) / a CONNECT_NAK.
    Actions onConnectAck(const RxConnectFrame& rx, const Settings& s);
    Actions onConnectNak(const RxConnectFrame& rx, const Settings& s);
    // A tone CONNECT_ACK is being listened for (the receiver routes a tone word here).
    bool connectAckToneExpected() const { return calling_.tone_expected; }

    // The operator's answer to the parked call (the caller checked the station is idle). Empty and
    // `ok` false when nothing is parked.
    Actions acceptCall(const Settings& s, const HandshakeTiming& t, bool& ok);
    Actions rejectCall(const Settings& s, const HandshakeTiming& t, bool& ok);

    // The CONNECT_ACK Connection keyed for the Answer it executed (the replay copy), with its tone
    // when it went as one.
    void answered(const Bytes& ack_frame,
                  const std::optional<waveform::tone_burst_ack::ToneBurstAckPayload>& tone,
                  uint16_t domain, bool narrowband);
    // The responder's handshake confirmed: the replay copy is obsolete.
    void handshakeConfirmed() { answered_ = Answered{}; }

    // The station entered a session (any way): our call is over, the tone wait ends, a held cancel
    // DISCONNECT is dropped.
    Actions sessionStarted();
    // The station left a session or a call (any way): the call, the tone wait, a parked call and the
    // replay copy are over. A held cancel DISCONNECT stays (it is the idle station's).
    Actions sessionEnded();
    // Everything starts over (Connection::reset): a parked call is dropped and the prompt cleared.
    Actions reset();

    // The protocol clock. The environment is read only when a CONNECT or the cancel is due.
    Actions tick(uint32_t elapsed_ms, const Settings& s, const HandshakeTiming& t, const Env& env);

    // A parked call no longer waits (the station stopped taking calls).
    Actions releaseParkedCall(const char* why) {
        Actions out;
        releaseParked(out, why);
        return out;
    }

    bool calling() const { return calling_.active; }
    int retries() const { return calling_.retries; }
    uint32_t msToNextConnect() const { return calling_.timer_ms; }
    Modulation forcedModulation() const { return calling_.forced_modulation; }
    CodeRate forcedCodeRate() const { return calling_.forced_code_rate; }
    const std::string& target() const { return calling_.target; }
    bool connectKeyed() const { return calling_.connect_keyed; }
    bool hasParkedCall() const { return parked_.active; }
    const std::string& parkedCallsign() const { return parked_.src_call; }
    uint32_t parkedHash() const { return parked_.active ? parked_.frame.src_hash : 0u; }
    uint32_t parkedSinceHeardMs() const { return parked_.since_heard_ms; }
    bool hasAckCopy() const { return !answered_.ack_frame.empty(); }
    bool ackWentAsTone() const { return answered_.tone.has_value(); }
    bool cancelPending() const { return !cancel_.frame.empty(); }

    // The name a call is shown by: its callsign, else its 24-bit hash (INV-OFFAIR-001).
    static std::string displayName(const std::string& src_call, uint32_t src_hash);

private:
    struct Calling {
        bool active = false;
        std::string target;
        uint32_t target_hash = 0;
        Modulation forced_modulation = Modulation::AUTO;
        CodeRate forced_code_rate = CodeRate::AUTO;
        bool first_pending = false;  // the first CONNECT waits for a clear channel
        int retries = 0;             // CONNECT timeouts so far
        uint32_t timer_ms = 0;       // to the next CONNECT
        uint32_t armed_ms = 0;       // the timer as armed when the last CONNECT keyed
        bool due = false;            // a CONNECT is due and held by listen-before-talk
        uint32_t defer_ms = 0;       // how long it has been held
        bool connect_keyed = false;  // a CONNECT of this call reached the transmitter
        bool tone_expected = false;
    };
    struct Parked {
        bool active = false;
        v2::ConnectFrame frame;
        std::string src_call;
        uint32_t since_heard_ms = 0;
        enum class Decision : uint8_t { Pending, Accept, Reject } decision = Decision::Pending;
    };
    struct Answered {
        Bytes ack_frame;
        std::optional<waveform::tone_burst_ack::ToneBurstAckPayload> tone;
        uint16_t domain = 0;
        bool narrowband = false;
        bool replayed = false;
        uint32_t replayed_at_ms = 0;  // session age at the last replay
    };
    struct Cancel {
        Bytes frame;
        uint32_t wait_ms = 0;
        uint32_t hold_ms = 0;
    };

    void keyConnect(Actions& out, const Settings& s, const HandshakeTiming& t, const Env& env,
                    bool retry);
    void endToneWait(Actions& out);
    void releaseParked(Actions& out, const char* why);
    void park(Actions& out, const RxConnectFrame& rx, const Settings& s, const HandshakeTiming& t);
    void decide(Actions& out, Parked::Decision d, const Settings& s, const HandshakeTiming& t);
    void answerParkedNow(Actions& out, const Settings& s);
    void tickCalling(Actions& out, uint32_t elapsed_ms, const Settings& s, const HandshakeTiming& t,
                     const Env& env);
    void tickCancel(Actions& out, uint32_t elapsed_ms, const HandshakeTiming& t, const Env& env);
    Sender senderOf(const RxConnectFrame& rx, const SessionView& session) const;
    CallPhase phaseOf(const SessionView& session) const;

    Calling calling_;
    Parked parked_;
    Answered answered_;
    Cancel cancel_;
};

}  // namespace call
}  // namespace protocol
}  // namespace ultra

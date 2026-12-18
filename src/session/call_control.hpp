#pragma once

// The CONNECT exchange as a pure step machine (docs/design/session.md): no audio, no threads, no
// clock of its own. The engine's control step feeds it what the station heard and sent and rx's
// decidedThrough(), and carries out the key-downs it asks for.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <initializer_list>
#include <limits>
#include <optional>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "session/control_check.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
#include "wire/field_widths.hpp"
#include "wire/reply_timing.hpp"
#include "wire/signature.hpp"
#include "wire/station.hpp"

namespace ultra::session {

struct CallSettings {
    wire::Callsign me;
    // The run's seed; each station's back-off and seq stream mixes in its own hash, so stations
    // given one seed still draw apart, and a simulated run replays exactly. A real station seeds
    // from its clock: a call's ACK key holds its seq (wire.md), so a restart on the same seed
    // would give its first call the last run's first key.
    std::uint64_t seed = 0;
    // The call's band (engine.md, The 500 Hz call): every frame this station keys goes on it.
    Band band = Band::Wide;
    int attempts = 6;  // Connects per call, the first included: at least 1
    // How long after its frames end on the air this station hears again (audio's deafAfterBound):
    // announced, rounded up to 10 ms, in its Connect and ConnectAck. At most 2550 ms.
    SampleTime deaf_after = 0;
    // How late after its not_before a reply's chirp may start: the engine gives
    // kMaxAnswerLateness, the protocol's envelope (tests may give less).
    SampleTime reply_slack = 0;
    // The operator's data rung for its calls, kNoRung or a rung of the catalog: a caller's Connect
    // names it (its forced rung) and an answerer names a Connect's forced rung, else this one.
    // kNoRung, the default: the answerer picks (rate's connect pick), kFirstDataRung where it
    // cannot.
    RungCode data_rung = kNoRung;
    // Short calls tried before the full Connect series (session.md, A short call): 0 here, full
    // only, for session's own tests; a station's default is one (engine::StationSettings). Any
    // short step that fails goes straight to the full Connect.
    int short_attempts = 0;
    // The full rate of a rung (rate's LadderRate entry) given the caller's deaf-after (its Connect
    // or frame 3 announces it; the engine's turn arithmetic): the answerer's pick reads it, rate's
    // connectPick on the call's chirp, long or short. Unset: no pick.
    std::function<double(RungCode, SampleTime caller_deaf_after)> full_rate = nullptr;
};

// The reply rule's constants are the protocol's (wire/reply_timing.hpp); session's names for them.
inline constexpr SampleTime kReplyGuard = wire::kReplyGuard;
inline constexpr SampleTime kMaxAnswerLateness = wire::kMaxAnswerLateness;
// The longest deaf-after a frame can announce (wire::ControlFrame's deaf_after_ms).
inline constexpr SampleTime kMaxDeafAfter = samplesFromMs(wire::kMaxDeafMs);

// A deaf-after as this station's frames announce it (Connect, ConnectAck): rounded up to whole
// wire::kDeafTickMs ticks. The peer times its replies from this, so it, not the bound it rounds,
// is what an observer of the air checks a reply against.
constexpr SampleTime announcedDeafAfter(SampleTime deaf_after) {
    constexpr SampleTime kTick = samplesFromMs(wire::kDeafTickMs);
    return (deaf_after + kTick - 1) / kTick * kTick;
}

// A control frame the station decoded, parsed: its chirp's start on this station's clock, and its
// length on the air, from the code it decoded at (tx::robustFrameSamples): a frame's end is never
// assumed from its kind.
struct Heard {
    wire::ControlFrame frame;
    SampleTime start;
    SampleTime samples;
    // Both call lengths use the request's chirp SNR for the first DATA rung. A nonfinite
    // reading leaves the fallback to connectRung.
    double channel_snr_db = -std::numeric_limits<double>::infinity();
};

// A short call's signature the station accepted (rx's event at a signature code, parsed by wire),
// and the code this station names for the peer's next frame: frame 3's on a call, frame 4's on
// an answer (rate's pick from the signature's reading; the engine's).
struct HeardSignature {
    wire::Signature signature;
    SampleTime start;
    SampleTime samples;
    wire::ControlCode named;
};

// Where a short caller expects the answer signature: its chirp starting in [from, to], from the
// callee (the receiver pins its hash).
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
};

enum class CallState : std::uint8_t { Idle, Calling, Answered, Connected };

enum class CallEventKind : std::uint8_t { Calling, Connected, CallFailed, Disconnected };

struct CallEvent {
    CallEventKind kind;
    wire::StationHash peer;
    // Connected's: the call's setup, the same at both ends. Its Connect's seq, its first DATA
    // rung, and a short call's frame 4 code (empty for the full Connect).
    std::uint16_t seq = 0;
    RungCode first_rung{1};
    std::optional<wire::ControlCode> short_code;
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
};

// The next job to take (monitoring, sweeps): its kind, the station it goes to (the call's when it
// was queued; an answer signature's is none), and the short code a ShortConnect or
// ShortConnectAck goes at (empty for every other frame: a signature's code is its kind's).
struct ControlJobInfo {
    ControlJob kind;
    wire::StationHash to;
    std::optional<wire::ControlCode> code;
};

enum class CallRole : std::uint8_t { Caller, Answerer };

// The first data rung where neither the operator nor the pick names one: the catalog's most
// robust.
inline constexpr RungCode kFirstDataRung{1};

// What the data path needs from the CONNECT exchange (docs/design/engine.md, The call's data
// setup), published once per call before any DATA can come: by the answerer when it takes its
// first ConnectAck (once on the air, the caller may key its first burst as soon as it ends: the
// answerer's Connected, on that key-down's report, is a period or more later), by the caller when
// it accepts the ConnectAck. A take is the irrevocable hand-off to the transmitter: exactly one
// report follows it, in order (nothing revokes a taken job).
struct DataSetup {
    CallRole role;
    wire::StationHash peer;
    std::uint16_t seq;
    // Changes with every exchange: a later setup, or an event of a later call, supersedes this.
    std::uint32_t generation;
    Band band;  // the call's (CallSettings::band): every DATA burst and ACK of the call is on it
    RungCode first_rung;
    SampleTime deaf_after;       // this station's, as its frames announced it (whole 10 ms)
    SampleTime peer_deaf_after;  // the peer's, as its latest frame announced it
    // When the peer hears again after its latest frame heard (the caller's first burst keys no
    // earlier), and that frame's chirp start (air time): the engine's CFO snapshot is that frame's
    // - the accepted ConnectAck at the caller, at the answerer the Connect its first committed
    // answer replied to (a later retry does not move it).
    SampleTime peer_free_at;
    SampleTime peer_frame_start;
    // The call's keys (CallControl::keys): its DATA and ACKs are sealed to the callee's callsign.
    CallKeys keys;
    // A measurement's OFDM window cap (engine::StationSettings::ofdm_window_cap): the engine sets
    // it on the setup it builds the call's data from; session leaves it unset.
    std::optional<std::size_t> ofdm_window_cap = std::nullopt;
};

// Reports arrive in the order jobs were taken, exactly once each (audio::Playout's order). A report
// of an ended exchange still determines identification and the peer's possible reply turn.
class CallControl {
   public:
    explicit CallControl(const CallSettings& settings);

    void takeCalls(bool on);
    // True when an idle station starts a call to a distinct address and queues its first job.
    bool call(const wire::Callsign& peer, std::uint16_t payload_bytes = 0);
    // Ends the call: a Disconnect once the peer hears again if it was connected, with this
    // station's Ident behind it on the same key-down; work not yet taken is dropped. A station not
    // yet connected identifies if it owes it (session.md, Identification).
    void hangUp();
    // The queued Disconnect (one a hang-up left, not yet taken) keys no earlier than `not_before`.
    // The engine holds it while a DATA burst it committed is on the air and its end unknown, then
    // sets the peer's latest possible answer's end (Codex on f6541dd6). Jobs behind it wait.
    void retimeDisconnect(SampleTime not_before);
    // The queued Disconnect is not needed (the peer's own Disconnect ended its call, or the peer
    // gave it up): it goes, and with it its Ident, so this station identifies alone if it owes it.
    void dropDisconnect();
    // A key-down of the engine's (DATA, an ACK) reached the air: it carried no callsign, so this
    // station owes an Ident at the end of the call.
    void keyedWithoutCallsign() { owes_ident_ = true; }
    // Air still owed to a previous turn, even across a redial to another station.
    void holdJobsUntil(SampleTime free_at) { air_free_at_ = std::max(air_free_at_, free_at); }
    // A held Disconnect never keys, but dropping it may release an Ident or a redial.
    bool closingWork() const;

    void heard(const Heard& heard);
    // A call addressed to this station (rx expects one while takesSignatureCalls()), or the
    // answer inside answerWindow().
    void heardSignature(const HeardSignature& heard);
    void sent(const Sent& sent);  // the report of the oldest job taken and not yet reported
    void advance(SampleTime decided_through);

    // The next job's not_before, if one waits. A job stays revocable (hang-up, an answer, a new
    // exchange) until taken, so the engine takes it only when its transmitter would key it.
    std::optional<SampleTime> nextJobAt() const;
    // The wire's longest control frame on `band`'s air: a long frame (Connect, ConnectAck, Ident).
    static SampleTime longFrameSamples(Band band);
    // When the key-down of a Disconnect heard ending at `end` ends: its sender's Ident follows it,
    // on the call's band.
    SampleTime disconnectKeyDownEnd(SampleTime end) const {
        return end + longFrameSamples(settings_.band);
    }
    // When the peer hears again after the latest frame heard from it (its end, its announced
    // deaf-after, the guard): link's first data burst after Connected keys no earlier.
    SampleTime peerFreeAt() const { return peer_free_at_; }
    // The air start of the latest frame accepted from the peer this exchange (a Connect's retry
    // included, ignored controls not); -1 before any.
    SampleTime lastPeerStart() const { return last_peer_start_; }
    // Whether the exchange's peer has proven its callsign (its Connect, ConnectAck or Ident): a
    // received file is delivered only then (session.md, Identification).
    bool peerIdentified() const { return identified_; }
    // How many times a peer proved its callsign in this station's exchanges: it moves once per
    // exchange, when peerIdentified becomes true (an engine event; a re-keyed Ident adds none).
    std::uint32_t identifications() const { return identifications_; }
    // The data path's ACK turns, for a short caller's Ident (session.md, Identification): the
    // callee keys no DATA ACK before it identified this station, so a heard one confirms the
    // Ident, and an unanswered turn before any keys the Ident again ahead of the next burst.
    void dataAnswered() { ident_unconfirmed_ = false; }
    void dataUnanswered();
    // The peer is deaf until `free_at` (learned outside session: a data turn's ACK, its sender's
    // announced deaf-after and the guard); a Disconnect waits for it (Codex on 90b2681a).
    void peerBusyUntil(SampleTime free_at) { peer_free_at_ = std::max(peer_free_at_, free_at); }
    std::optional<ControlJobInfo> nextJob() const;  // the one takeJob gives next
    std::optional<tx::TxJob> takeJob();
    std::optional<CallEvent> takeEvent();
    std::optional<DataSetup> takeSetup();
    // The generation of the setup this exchange published, while it stands: nullopt once the
    // exchange ends (a hang-up, a failure, a Disconnect, a renewed call - which can end one without
    // a Disconnected event while Answered) and until the next publication. The engine compares it
    // after every step and drops a setup it installed that is no longer current, with its windows,
    // jobs and expectation (Codex on #143).
    std::optional<std::uint32_t> setupGeneration() const;

    CallState state() const { return state_; }
    Acceptance acceptance() const;
    // The short call's frame awaited, at its code: frame 3 (with FirstContact) or frame 4 (with
    // FromPeer). ControlCheck admits a short kind only at it.
    std::optional<wire::ControlCode> acceptanceCode() const { return short_code_; }
    // Whether rx should expect a call signature to this station (it pins this station's hash).
    bool takesSignatureCalls() const;
    // A short caller waiting for the answer signature.
    std::optional<AnswerWindow> answerWindow() const { return answer_window_; }
    wire::StationHash peer() const { return peer_; }
    // The keys its checks seal and read under: this station's callsign key, and the call's
    // callee's (this station's own when it answered, the called station's when it called).
    CallKeys keys() const { return {own_key_, callee_key_}; }
    // The call's seq (meaningful while acceptance() is FromPeer): with the peer, the call's
    // identity. A renewed call (the peer called anew while connected) keeps the peer and the
    // FromPeer acceptance but not the seq.
    std::uint16_t callSeq() const { return seq_; }

   private:
    // Where a short call stands (none: the full exchange, or no call).
    enum class ShortStep : std::uint8_t { None, Calling, Requesting, Answering, Accepting };
    struct Queued {
        ControlJob kind;
        std::uint32_t exchange;
        tx::TxJob job;
        std::optional<wire::ControlCode> code;
        wire::StationHash to;
        bool teardown = false;  // a Disconnect or a closing Ident: survives its exchange's end
    };
    struct Taken {
        ControlJob kind;
        std::uint32_t exchange;
    };

    void endExchange();
    void sendConnect(SampleTime not_before);
    void onConnect(const Heard& heard);
    void waitForCrossedAnswer(const Heard& heard);
    void answerAgain(const Heard& heard);
    void queueAck();
    // The call's first data rung, long or short (call_pick.cpp): `offered` the caller's mask,
    // `forced` its forced rung (kNoRung: none).
    RungCode connectRung(const Heard& heard, std::uint8_t offered, RungCode forced) const;
    // data_rung, or kFirstDataRung where the operator left the pick to the answerer.
    RungCode configuredRung() const {
        return settings_.data_rung == kNoRung ? kFirstDataRung : settings_.data_rung;
    }
    void onConnectAck(const Heard& heard);
    void onDisconnect(const Heard& heard);
    void onIdent(const Heard& heard);
    void notePeer(const Heard& heard, std::uint16_t deaf_after_ms);
    void timeOut(SampleTime deadline, SampleTime decided_through);  // the deadline that ran out
    void emit(CallEventKind kind);
    void publishSetup(CallRole role);
    void encodingFailed();
    // A job of `bodies`' frames, in order, on one key-down. False ends the exchange.
    bool queue(ControlJob kind, std::initializer_list<wire::FrameBody> bodies,
               SampleTime not_before, std::optional<wire::ControlCode> code = std::nullopt);
    // The call ended: this station identifies, no earlier than `not_before`, if it keyed since
    // its callsign was last on the air and no Ident is already queued to do it.
    void identifyAtEnd(SampleTime not_before);
    // The short call (call_short.cpp).
    void sendCallSignature(SampleTime not_before);
    void onCallSignature(const HeardSignature& heard);
    void onAnswerSignature(const HeardSignature& heard);
    void queueSignature(ControlJob kind, const wire::Signature& signature, SampleTime not_before);
    void onShortConnect(const Heard& heard);
    void onShortConnectAck(const Heard& heard);
    void endShort();
    void becomeAnswerer();
    void identify(const wire::Callsign& peer);
    wire::Ident ident() const { return wire::Ident{settings_.me, peer_callsign_}; }
    void drawSeq();
    void shortSent(const Taken& taken, const Sent& sent);
    SampleTime calleeIdentOver(SampleTime answer_end, SampleTime deaf_after) const;
    void leaveReplyTurn();
    // The latest start of the peer's reply to a frame this station sent (link::replyWindow): past
    // the later of when it hears again and the deaf-after it announced, at this call's slack.
    SampleTime replyLatest(const Sent& sent, SampleTime announced) const;
    void shortTimeOut(SampleTime deadline, SampleTime decided_through);
    std::uint8_t deafClass() const;
    bool ackWaiting() const;
    bool onAir(ControlJob kind) const;  // a job of this exchange taken, not yet reported
    SampleTime exchangeSamples() const;
    // When the peer, heard ending at `heard_end`, hears again (link::replyNotBefore at its
    // deaf-after).
    SampleTime peerFreeAfter(SampleTime heard_end) const;
    // When an answer this station may have missed, started by `deadline`, has surely ended and
    // its sender hears again: a long frame, then the wire's longest deaf-after (the sender's is
    // unknown, unheard).
    SampleTime missedAnswerOver(SampleTime deadline) const;

    CallSettings settings_;
    wire::StationHash me_;
    std::uint32_t own_key_;                 // callsignKey(settings.me)
    std::uint32_t callee_key_;              // the call's callee: set by call() and by every answer
    std::optional<wire::Callsign> called_;  // the callsign this station called, while it calls
    std::uint16_t payload_bytes_ = 0;       // frozen at dial for both requests and all retries
    // This station keyed since its callsign was last on the air (a signature, a short frame, a
    // Disconnect alone, DATA, an ACK): it identifies when its call ends. Read from the reports,
    // in air order.
    bool owes_ident_ = false;
    // The peer's callsign once this station knows it: the one it called, or the one the peer
    // proved (its Connect, ConnectAck or Ident). An Ident names it.
    std::optional<wire::Callsign> peer_callsign_;
    SampleTime announced_;  // the deaf-after as the frames carry it (whole 10 ms)
    std::uint64_t rng_;
    bool taking_calls_ = false;
    // The peer's callsign is proven: a long frame of the exchange carried it (wire refuses one
    // whose callsign does not hash to its sender), its Connect, ConnectAck or Ident.
    bool identified_ = false;
    std::uint32_t identifications_ = 0;
    CallState state_ = CallState::Idle;
    std::uint32_t exchange_ = 0;  // a call or an answer; reports of earlier ones change nothing
    wire::StationHash peer_ = wire::kNoStation;
    std::uint16_t seq_ = 0;
    int attempt_ = 0;
    std::optional<SampleTime> deadline_;     // Calling: the ConnectAck's chirp starts by then
    std::optional<SampleTime> retry_at_;     // Calling: the back-off's retry, not yet queued
    SampleTime last_peer_start_ = -1;        // the latest frame heard from the peer this exchange
    SampleTime peer_free_at_ = 0;            // the peer hears again (its last frame + deaf-after)
    SampleTime air_free_at_ = 0;             // independent of the current peer, exchange and queue
    SampleTime callee_ident_until_ = 0;      // only if abandoning a short attempt
    SampleTime peer_deaf_after_ = 0;         // as the peer's latest frame announced it
    bool setup_published_ = false;           // this exchange's DataSetup
    std::optional<SampleTime> connect_end_;  // Calling: our latest Connect's end on the air
    ShortStep short_ = ShortStep::None;
    int short_attempt_ = 0;
    bool ident_unconfirmed_ = false;  // a short caller's Ident, until a DATA ACK is heard
    std::optional<wire::ControlCode> short_code_;  // the short frame awaited, at its code
    std::optional<wire::ControlCode> setup_code_;  // a short call's frame 4 code, once named
    std::optional<AnswerWindow> answer_window_;
    RungCode first_rung_{1};   // the first DATA rung agreed during setup
    std::deque<Queued> jobs_;  // to take
    std::deque<Taken> taken_;  // taken, awaiting their report
    std::deque<CallEvent> events_;
    std::optional<DataSetup> setup_;  // published, not yet taken: a later one replaces it
};

}  // namespace ultra::session

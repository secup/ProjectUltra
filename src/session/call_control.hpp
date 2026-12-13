#pragma once

// The CONNECT exchange as a pure step machine (docs/design/session.md): no audio, no threads, no
// clock of its own. The engine's control step feeds it what the station heard and sent and rx's
// decidedThrough(), and carries out the key-downs it asks for.

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::session {

struct CallSettings {
    wire::Callsign me;
    // The run's seed; each station's back-off and seq stream mixes in its own hash, so stations
    // given one seed still draw apart, and a simulated run replays exactly. A real station seeds
    // from its clock: a call's ACK key holds its seq (wire.md), so a restart on the same seed
    // would give its first call the last run's first key.
    std::uint64_t seed = 0;
    int attempts = 6;  // Connects per call, the first included: at least 1
    // How long after its frames end on the air this station hears again (audio's deafAfterBound):
    // announced, rounded up to 10 ms, in its Connect and ConnectAck. At most 2550 ms.
    SampleTime deaf_after = 0;
    // How late after its not_before a reply's chirp may start: the engine gives
    // kMaxAnswerLateness, the protocol's envelope (tests may give less).
    SampleTime reply_slack = 0;
};

// The guard G on a reply's start: the receiver's error on a frame's end, and the clock offset.
inline constexpr SampleTime kReplyGuard = 480;

// The protocol's answer envelope, a wire-level constant like kReplyGuard: every station starts a
// reply's chirp on the air no later than this after the reply's not_before, so every caller waits
// this long past it. A station's own lateness - capture latency, the receiver's decision lag, its
// decode bound, its control and output periods, key-up (PTT command and T/R, or the VOX lead-in)
// and output latency - is its own to keep within it (engine::answerLateness); the caller cannot
// know the peer's. 1.5 s: the slowest supported station (500 ms CAT, 200 ms card buffers each
// way) needs about 1.2 s; one such wait per failed attempt, against a 17 s exchange.
inline constexpr SampleTime kMaxAnswerLateness = 72000;

// A control frame the station decoded, parsed: its chirp's start on this station's clock.
struct Heard {
    wire::ControlFrame frame;
    Modulation modulation;
    SampleTime start;
};

// A key-down that left the air (audio::KeyDownReport): its frames' last sample + 1, and when the
// receiver hears again.
struct Sent {
    SampleTime frame_end;
    SampleTime hears_again;
};

enum class CallState : std::uint8_t { Idle, Calling, Answered, Connected };

enum class CallEventKind : std::uint8_t { Calling, Connected, CallFailed, Disconnected };

struct CallEvent {
    CallEventKind kind;
    wire::StationHash peer;
};

// What rx should accept: nothing, a Connect to this station from anyone
// (wire::firstContactAccepts), or the peer's frames (wire::infoBlockAccepts with pairKey(peer,
// me)). Robust long control frames, 16-FSK and DBPSK, in every case.
enum class Acceptance : std::uint8_t { None, FirstContact, FromPeer };

// Reports arrive in the order jobs were taken, exactly once each (audio::Playout's order). A report
// of a job from an earlier exchange (a call or an answer since ended) only keeps that order.
class CallControl {
   public:
    explicit CallControl(const CallSettings& settings);

    void takeCalls(bool on);
    // Calls `peer` (Idle only), on 16-FSK.
    void call(const wire::Callsign& peer);
    // Ends the call: a Disconnect once the peer hears again if it was connected; work not yet
    // taken is dropped.
    void hangUp();

    void heard(const Heard& heard);
    void sent(const Sent& sent);  // the report of the oldest job taken and not yet reported
    void advance(SampleTime decided_through);

    // The next job's not_before, if one waits. A job stays revocable (hang-up, an answer, a new
    // exchange) until taken, so the engine takes it only when its transmitter would key it.
    std::optional<SampleTime> nextJobAt() const;
    std::optional<tx::TxJob> takeJob();
    std::optional<CallEvent> takeEvent();

    CallState state() const { return state_; }
    Acceptance acceptance() const;
    wire::StationHash peer() const { return peer_; }
    // The call's seq (meaningful while acceptance() is FromPeer): with the peer, the call's
    // identity. A renewed call (the peer called anew while connected) keeps the peer and the
    // FromPeer acceptance but not the seq.
    std::uint16_t callSeq() const { return seq_; }

   private:
    enum class JobKind : std::uint8_t { Connect, ConnectAck, Disconnect };
    struct Queued {
        JobKind kind;
        std::uint32_t exchange;
        tx::TxJob job;
    };
    struct Taken {
        JobKind kind;
        std::uint32_t exchange;
    };

    void endExchange();
    void sendConnect(SampleTime not_before);
    void onConnect(const Heard& heard);
    void waitForCrossedAnswer(const Heard& heard);
    void answerAgain(const Heard& heard);
    void queueAck();
    void onConnectAck(const Heard& heard);
    void onDisconnect(const Heard& heard);
    void notePeer(const Heard& heard, std::uint16_t deaf_after_ms);
    void timeOut(SampleTime deadline, SampleTime decided_through);  // the deadline that ran out
    void emit(CallEventKind kind);
    void queue(JobKind kind, const wire::FrameBody& body, SampleTime not_before);
    bool ackWaiting() const;
    bool onAir(JobKind kind) const;  // a job of this exchange taken, not yet reported
    SampleTime exchangeSamples() const;

    CallSettings settings_;
    wire::StationHash me_;
    SampleTime announced_;  // the deaf-after as the frames carry it (whole 10 ms)
    std::uint64_t rng_;
    bool taking_calls_ = false;
    CallState state_ = CallState::Idle;
    std::uint32_t exchange_ = 0;  // a call or an answer; reports of earlier ones change nothing
    wire::StationHash peer_ = wire::kNoStation;
    std::uint16_t seq_ = 0;
    Modulation modulation_ = Modulation::Fsk16;
    int attempt_ = 0;
    std::optional<SampleTime> deadline_;     // Calling: the ConnectAck's chirp starts by then
    std::optional<SampleTime> retry_at_;     // Calling: the back-off's retry, not yet queued
    SampleTime last_peer_start_ = -1;        // the latest frame heard from the peer this exchange
    SampleTime peer_free_at_ = 0;            // the peer hears again (its last frame + deaf-after)
    std::optional<SampleTime> connect_end_;  // Calling: our latest Connect's end on the air
    std::deque<Queued> jobs_;                // to take
    std::deque<Taken> taken_;                // taken, awaiting their report
    std::deque<CallEvent> events_;
};

}  // namespace ultra::session

#pragma once

// The CONNECT exchange as a pure step machine (docs/design/session.md): no audio, no threads, no
// clock of its own. The engine's control step feeds it what the station heard and sent and rx's
// decidedThrough(), and carries out the key-downs it asks for.

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <utility>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::session {

struct CallSettings {
    wire::Callsign me;
    std::uint64_t seed = 0;  // the back-off's draws: a simulated run replays exactly
    int attempts = 6;        // Connects per call, the first included
    // How long after its frames end on the air this station hears again (audio::Playout's bound):
    // announced in its Connect and ConnectAck.
    SampleTime deaf_after = 0;
    // From a reply's earliest start to its chirp being decided at worst: the peer's decode bound
    // C_max and key-up K_max, one receiver step and the analytic filter's delay.
    SampleTime reply_slack = 0;
};

// The guard G on a reply's start: the receiver's error on a frame's end, and the clock offset.
inline constexpr SampleTime kReplyGuard = 480;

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

class CallControl {
   public:
    explicit CallControl(const CallSettings& settings);

    void takeCalls(bool on);
    // Calls `peer` (Idle only), on 16-FSK.
    void call(const wire::Callsign& peer);
    void hangUp();

    void heard(const Heard& heard);
    void sent(const Sent& sent);  // the report of the oldest job taken and not yet reported
    void advance(SampleTime decided_through);

    std::optional<tx::TxJob> takeJob();
    std::optional<CallEvent> takeEvent();

    CallState state() const { return state_; }
    Acceptance acceptance() const;
    wire::StationHash peer() const { return peer_; }

   private:
    enum class JobKind : std::uint8_t { Connect, ConnectAck, Disconnect };

    void startCall(wire::StationHash peer, const wire::Callsign& callsign);
    void sendConnect(SampleTime not_before);
    void queueAck(const Heard& heard);
    void onConnect(const Heard& heard);
    void onConnectAck(const Heard& heard);
    void emit(CallEventKind kind);
    void queue(JobKind kind, const wire::FrameBody& body, SampleTime not_before);
    SampleTime exchangeSamples() const;

    CallSettings settings_;
    wire::StationHash me_;
    std::uint64_t rng_;
    bool taking_calls_ = false;
    CallState state_ = CallState::Idle;
    wire::StationHash peer_ = wire::kNoStation;
    std::uint16_t seq_ = 0;
    Modulation modulation_ = Modulation::Fsk16;
    int attempt_ = 0;
    std::optional<SampleTime> deadline_;  // Calling: the ConnectAck's chirp starts by then
    std::deque<std::pair<JobKind, tx::TxJob>> jobs_;  // to take
    std::deque<JobKind> in_flight_;                   // taken, awaiting their report
    std::deque<CallEvent> events_;
};

}  // namespace ultra::session

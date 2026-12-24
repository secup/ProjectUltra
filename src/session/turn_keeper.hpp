#pragma once

// Whose turn it is in a call kept open (docs/design/link.md, Turn hand-over): one station's side of
// the state table, with no clock, frame or key-down of its own. The engine reports what it handed
// to its transmitter and what it heard, and asks what this station may start.

#include <cstdint>

#include "base/sample_time.hpp"
#include "link/turn_timing.hpp"
#include "session/call_types.hpp"
#include "wire/control_frame.hpp"

namespace ultra::session {

enum class TurnState : std::uint8_t {
    Sending,    // its transfer runs
    Receiving,  // the peer's does
    Granting,   // it gave the turn away and waits out the grant's span
    Granted,    // it may use the turn inside the span
    Silent,     // the span passed without an answer: nothing until a new attempt
    Holding,    // the turn is its own, its batch acknowledged or the peer's Empty heard
    Waiting,    // it said Empty: the peer holds the turn
};

class TurnKeeper {
   public:
    // Attempts of one grant before the call ends.
    static constexpr std::uint8_t kMaxAttempts = 3;
    // A grantee's bursts before one is answered: its first and one retry.
    static constexpr int kMaxUnanswered = 2;

    // The call's first transfer, turn 0: the caller sends.
    explicit TurnKeeper(DataRole role)
        : state_(role == DataRole::Sender ? TurnState::Sending : TurnState::Receiving) {}

    TurnState state() const { return state_; }
    std::uint16_t turn() const { return turn_; }       // the last number used
    std::uint8_t attempt() const { return attempt_; }  // of its grant
    // Holds the turn, a grant still out included: this station alone starts anything, once
    // freeAt() has passed.
    bool holds() const {
        return state_ == TurnState::Sending || state_ == TurnState::Holding ||
               state_ == TurnState::Granting;
    }

    // The holder. Every byte of its batch is acknowledged.
    void batchDone();
    // Whether it may key a Grant at `now`: holding, or once an unanswered one's span has passed.
    // None after the last attempt, nor past the last turn number: the call closes.
    bool mayGrant(SampleTime now) const;
    // Whether it may start anything else at `now`, the Disconnect included: a grant out, its last
    // attempt too, holds the air until its span has passed.
    bool mayStart(SampleTime now) const;
    // The Grant is handed to the transmitter: from here the turn is given, whatever its report
    // says.
    void grantTaken();
    // Its report: the end it had planned or reached, the later, on this station's clock.
    void grantSent(SampleTime end, const link::GrantTiming& timing);
    // An answer to a burst of the granted turn is handed over: no more grants of it.
    void answerTaken();
    // Its next batch may start without a grant: only behind the peer's Empty, which left it
    // listening for that turn. Behind this station's own batch the peer still listens for that one.
    bool maySendNext() const;
    void sendNext();

    // The peer's TurnOver, its end heard at `end`. False: stale, or none this station waits for.
    bool heard(const wire::TurnOver& word, SampleTime end, const link::GrantTiming& timing);

    // The grantee. Whether a burst handed over now, its end planned at `burst_end`, leaves its
    // answer inside the span.
    bool mayBurst(SampleTime burst_end) const;
    void burstTaken();
    // Whether an Empty, its end planned at `end`, still falls inside the first burst's place.
    bool mayDecline(SampleTime end) const;
    void emptyTaken();
    // A usable ACK of this turn: the bound is lifted.
    void acknowledged();
    // After an Empty: a burst of the peer's next turn was read.
    void burstHeard();
    // Everything heard up to here is decided.
    void advance(SampleTime decided_through);

   private:
    bool turnsLeft() const;
    void pass(TurnState next);  // to the next turn's number

    TurnState state_;
    std::uint16_t turn_ = 0;
    bool peer_waits_ = false;  // Holding: the peer said Empty
    std::uint8_t attempt_ = 0;
    int bursts_ = 0;          // Granted: handed over, unanswered
    bool reported_ = false;   // Granting: the grant's end is known
    SampleTime fence_ = 0;    // Granting: nothing starts before it
    SampleTime until_ = 0;    // Granted: the span's end
    SampleTime reserve_ = 0;  // and what a burst reserves past its own end
};

}  // namespace ultra::session

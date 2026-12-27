#pragma once

// Whose turn it is in a call kept open (docs/design/link.md, Turn hand-over): one station's side of
// the state table, with no clock, frame or key-down of its own. The engine reports what it handed
// to its transmitter and what it heard, and asks what this station may start.

#include <cstdint>
#include <optional>

#include "base/sample_time.hpp"
#include "link/turn_timing.hpp"
#include "session/call_types.hpp"
#include "wire/control_frame.hpp"
#include "wire/reply_timing.hpp"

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
    // A grantee's bursts in one attempt before one is answered: its first and one retry.
    static constexpr int kMaxUnanswered = 2;

    // The call's first transfer, turn 0: the caller sends.
    explicit TurnKeeper(DataRole role)
        : state_(role == DataRole::Sender ? TurnState::Sending : TurnState::Receiving) {}

    TurnState state() const { return state_; }
    std::uint16_t turn() const { return turn_; }       // the last number used
    std::uint8_t attempt() const { return attempt_; }  // of its grant
    // Turns since the last that carried content, or since the call came up. Both ends count them
    // alike, whichever frame was lost and sent again.
    int idleTurns() const { return turn_ - content_turn_; }
    // Holds the turn, a grant still out included: this station alone starts anything, once
    // freeAt() has passed.
    bool holds() const {
        return state_ == TurnState::Sending || state_ == TurnState::Holding ||
               state_ == TurnState::Granting;
    }

    // The holder. Every byte of its batch is acknowledged.
    void batchDone();
    // `decided`: everything that arrived up to there is decided, so no burst of the granted turn is
    // still being read. Whether it may key a Grant: holding, or once an unanswered one's span has
    // passed. None after the last attempt, nor past the last turn number: the call closes.
    bool mayGrant(SampleTime decided) const;
    // Whether it may start anything else, the Disconnect included: a grant out, its last
    // attempt too, holds the air until its span has passed.
    bool mayStart(SampleTime decided) const;
    // The Grant is handed to the transmitter: from here the turn is given, whatever its report
    // says.
    void grantTaken();
    // Its report: the end it had planned or reached, the later, on this station's clock.
    void grantSent(SampleTime end, const link::GrantTiming& timing);
    // The next Grant's numbers: a new turn's first attempt, or the same turn's next.
    struct Grant {
        std::uint16_t turn;
        std::uint8_t attempt;
    };
    Grant nextGrant() const;
    // Its next batch may start without a grant: only behind the peer's Empty, which left it
    // listening for that turn. Behind this station's own batch the peer still listens for that one.
    bool maySendNext() const;
    void sendNext();

    // The peer's TurnOver, its end heard at `end`. False: stale, or none this station waits for.
    bool heard(const wire::TurnOver& word, SampleTime end, const link::GrantTiming& timing);

    // The grantee. Whether a burst handed over now, its end planned at `burst_end`, leaves its
    // answer inside the span.
    bool mayBurst(SampleTime burst_end) const;
    void burstTaken();  // no bound but a grantee's counts it
    // The latest starts on the air: of a burst of `samples`, and of a reply to the grant.
    SampleTime burstBy(SampleTime samples) const { return until_ - reserve_ - samples; }
    SampleTime replyBy() const { return reply_by_; }
    // When a peer that heard no reply has surely granted for the last time, its frames `frame`
    // long: to the grant heard, or to one it keys by `keyed_by`.
    SampleTime grantsOver(SampleTime frame) const { return grantsOver(reply_by_, frame); }
    SampleTime grantsOver(SampleTime keyed_by, SampleTime frame) const {
        return keyed_by + kMaxAttempts * (frame + attempt_span_);
    }
    // When that peer grants the turn again, had it heard no reply to the latest attempt.
    SampleTime nextAttempt() const { return reply_by_ + attempt_span_ - wire::kMaxAnswerLateness; }
    // The end of the air a grant holds, while mayStart waits for it: known once it is reported.
    std::optional<SampleTime> fence() const {
        return state_ == TurnState::Granting && reported_ ? std::optional(fence_) : std::nullopt;
    }
    // Whether an Empty may start at `start`: where a reply to the grant may, and only if no burst
    // of this turn went out in any attempt.
    bool mayDecline(SampleTime start) const;
    void emptyTaken();
    // A usable ACK of this turn: the bound is lifted.
    void acknowledged();
    // Either way of waiting for the peer: a burst of its turn was read, or an answer to one is due.
    // The peer has the turn; a granter grants it no more, so a repeated Grant always means that
    // nothing of the turn was read and both ends start its transfer afresh.
    void burstHeard();
    // Everything heard up to here is decided. A grantee whose bursts all went unanswered may key
    // one more inside the span of the next attempt it did not hear.
    void advance(SampleTime decided_through);

   private:
    bool turnsLeft() const;
    void pass(TurnState next);   // to the next turn's number
    void carry(TurnState next);  // this turn has content

    TurnState state_;
    std::uint16_t turn_ = 0;
    std::uint16_t content_turn_ = 0;
    bool peer_waits_ = false;  // Holding: the peer said Empty
    std::uint8_t attempt_ = 0;
    bool begun_ = false;           // this turn, in any attempt: a burst was handed over
    SampleTime reply_by_ = 0;      // Granted: the latest start of a reply to the grant
    int bursts_ = 0;               // Granted: handed over, unanswered
    bool reported_ = false;        // Granting: the grant's end is known
    SampleTime fence_ = 0;         // Granting: nothing starts before it
    SampleTime until_ = 0;         // Granted: the span's end
    bool presumed_ = false;        // Granted, Silent: the next attempt's span was used so
    link::NextSpan next_{};        // and that span
    SampleTime attempt_span_ = 0;  // and the granter's wait behind each attempt
    SampleTime reserve_ = 0;       // and what a burst reserves past its own end
};

}  // namespace ultra::session

#include "session/turn_keeper.hpp"

#include <cassert>
#include <limits>

#include "wire/reply_timing.hpp"

namespace ultra::session {

void TurnKeeper::pass(TurnState next) {
    assert(turn_ < std::numeric_limits<std::uint16_t>::max());
    ++turn_;
    peer_waits_ = false;
    attempt_ = 0;
    begun_ = false;
    state_ = next;
}

void TurnKeeper::carry(TurnState next) {
    content_turn_ = turn_;
    state_ = next;
}

bool TurnKeeper::turnsLeft() const {
    return turn_ < std::numeric_limits<std::uint16_t>::max();
}

void TurnKeeper::batchDone() {
    if (state_ == TurnState::Sending) state_ = TurnState::Holding;
}

bool TurnKeeper::maySendNext() const {
    return peer_waits_ && turnsLeft();
}

bool TurnKeeper::mayStart(SampleTime decided) const {
    if (state_ == TurnState::Granting) return reported_ && decided >= fence_;
    return state_ == TurnState::Holding || state_ == TurnState::Sending;
}

bool TurnKeeper::mayGrant(SampleTime decided) const {
    if (state_ == TurnState::Granting) return attempt_ < kMaxAttempts && mayStart(decided);
    return state_ == TurnState::Holding && turnsLeft();
}

void TurnKeeper::grantTaken() {
    assert(state_ == TurnState::Holding || state_ == TurnState::Granting);
    if (state_ == TurnState::Holding) pass(TurnState::Granting);
    ++attempt_;
    reported_ = false;
}

void TurnKeeper::grantSent(SampleTime end, const link::GrantTiming& timing) {
    if (state_ != TurnState::Granting) return;
    fence_ = link::grantFence(end, timing);
    reported_ = true;
}

TurnKeeper::Grant TurnKeeper::nextGrant() const {
    if (state_ == TurnState::Granting) return {turn_, static_cast<std::uint8_t>(attempt_ + 1)};
    return {static_cast<std::uint16_t>(turn_ + 1), 1};
}

void TurnKeeper::sendNext() {
    assert(maySendNext());
    pass(TurnState::Sending);
    carry(TurnState::Sending);
}

bool TurnKeeper::heard(const wire::TurnOver& word, SampleTime end,
                       const link::GrantTiming& timing) {
    if (word.word == wire::TurnWord::Empty) {
        if (state_ != TurnState::Granting || word.turn != turn_ || word.attempt != attempt_)
            return false;
        state_ = TurnState::Holding;
        peer_waits_ = true;
        return true;
    }
    const bool next = (state_ == TurnState::Receiving || state_ == TurnState::Waiting) &&
                      word.turn != 0 && word.turn - 1 == turn_;
    const bool again = (state_ == TurnState::Granted || state_ == TurnState::Silent ||
                        state_ == TurnState::Waiting) &&
                       word.turn == turn_ && word.attempt > attempt_;
    if (!next && !again) return false;
    if (next) pass(TurnState::Granted);
    state_ = TurnState::Granted;
    attempt_ = word.attempt;
    bursts_ = 0;
    reply_by_ = link::replyNotBefore(end, timing.granter_deaf_after) + wire::kMaxAnswerLateness;
    until_ = end + link::grantSpan(timing);
    reserve_ = link::grantAnswerSpan(timing);
    attempt_span_ = link::grantFence(0, timing);
    next_ = link::nextGrantSpan(end, timing);
    presumed_ = false;
    return true;
}

bool TurnKeeper::mayBurst(SampleTime burst_end) const {
    return state_ == TurnState::Granted && bursts_ < kMaxUnanswered &&
           burst_end + reserve_ <= until_;
}

void TurnKeeper::burstTaken() {
    if (state_ != TurnState::Granted) return;
    assert(bursts_ < kMaxUnanswered);
    ++bursts_;
    begun_ = true;
    carry(TurnState::Granted);
}

bool TurnKeeper::mayDecline(SampleTime start) const {
    return state_ == TurnState::Granted && !begun_ && start <= reply_by_;
}

void TurnKeeper::emptyTaken() {
    assert(state_ == TurnState::Granted && !begun_);
    state_ = TurnState::Waiting;
}

void TurnKeeper::acknowledged() {
    if ((state_ == TurnState::Granted || state_ == TurnState::Silent) && bursts_ > 0)
        state_ = TurnState::Sending;
}

void TurnKeeper::burstHeard() {
    if (state_ == TurnState::Waiting && turnsLeft())
        pass(TurnState::Receiving);
    else if (state_ != TurnState::Granting)
        return;
    carry(TurnState::Receiving);
}

void TurnKeeper::advance(SampleTime decided_through) {
    if (state_ == TurnState::Granted && decided_through > until_) state_ = TurnState::Silent;
    // The peer read a burst and listens on, its answers lost, or it has just granted again unheard.
    if (state_ != TurnState::Silent || !begun_ || presumed_ || attempt_ >= kMaxAttempts ||
        decided_through < next_.from)
        return;
    presumed_ = true;
    state_ = TurnState::Granted;
    bursts_ = kMaxUnanswered - 1;
    until_ = next_.until;
}

}  // namespace ultra::session

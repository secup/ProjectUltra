// Whose turn it is (docs/design/link.md, Turn hand-over): the rules one at a time. The two stations
// against each other: test_turn_exchange.cpp.

#include <cstdint>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "link/turn_timing.hpp"
#include "session/call_types.hpp"
#include "session/turn_keeper.hpp"
#include "wire/control_frame.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::session {

namespace {

constexpr link::GrantTiming kTiming{.granter_deaf_after = 4800,
                                    .grantee_deaf_after = 9600,
                                    .burst = 600'000,
                                    .answer = 80'000,
                                    .grant = 100'000};
constexpr SampleTime kSpan = link::grantSpan(kTiming);
constexpr SampleTime kReserve = link::grantAnswerSpan(kTiming);

wire::TurnOver wordOf(wire::TurnWord word, std::uint16_t turn, std::uint8_t attempt) {
    return {word, turn, attempt, RungCode{1}, 100};
}

wire::TurnOver grant(std::uint16_t turn, std::uint8_t attempt) {
    return wordOf(wire::TurnWord::Grant, turn, attempt);
}

wire::TurnOver empty(std::uint16_t turn, std::uint8_t attempt) {
    return wordOf(wire::TurnWord::Empty, turn, attempt);
}

// A caller that has sent its batch and granted turn 1, its grant ending at 0.
TurnKeeper granted() {
    TurnKeeper keeper(DataRole::Sender);
    keeper.batchDone();
    CHECK(keeper.mayGrant(0));
    keeper.grantTaken();
    keeper.grantSent(0, kTiming);
    return keeper;
}

// A callee that took turn 1, heard ending at 0.
TurnKeeper grantee() {
    TurnKeeper keeper(DataRole::Receiver);
    CHECK(keeper.heard(grant(1, 1), 0, kTiming));
    return keeper;
}

}  // namespace

ULTRA_TEST(aGrantHoldsTheAirUntilItsSpanIsOver) {
    TurnKeeper keeper(DataRole::Sender);
    CHECK(!keeper.mayGrant(0));  // its batch is not done
    keeper.batchDone();
    CHECK(keeper.nextGrant().turn == 1 && keeper.nextGrant().attempt == 1);
    keeper.grantTaken();
    constexpr SampleTime kFar = 100 * kSpan;
    CHECK(keeper.turn() == 1 && keeper.attempt() == 1);
    CHECK(!keeper.mayGrant(kFar) && !keeper.mayStart(kFar));  // its report has not come
    constexpr SampleTime kFence = link::grantFence(0, kTiming);
    static_assert(kFence > kSpan);
    for (std::uint8_t attempt = 1; attempt <= TurnKeeper::kMaxAttempts; ++attempt) {
        keeper.grantSent(0, kTiming);
        CHECK(!keeper.mayStart(kFence - 1) && keeper.mayStart(kFence));
        CHECK(!keeper.mayGrant(kFence - 1));
        CHECK(keeper.mayGrant(kFence) == (attempt < TurnKeeper::kMaxAttempts));
        CHECK(keeper.nextGrant().turn == 1 && keeper.nextGrant().attempt == attempt + 1);
        if (attempt < TurnKeeper::kMaxAttempts) keeper.grantTaken();
    }
    CHECK(keeper.turn() == 1);
}

// Both clocks 200 ppm off: the grantee's span lasts S x 1.0002 / 0.9998 on the granter's.
ULTRA_TEST(theClockMarginCoversBothClocks) {
    for (const SampleTime span : {SampleTime{1'697'248}, SampleTime{2'196'536}, kSpan}) {
        const SampleTime stretch = link::clockStretch(span);
        CHECK(stretch * 4999 >= span * 2 && (stretch - 1) * 4999 < span * 2);
    }
}

ULTRA_TEST(onlyTheAwaitedWordCounts) {
    TurnKeeper keeper = granted();
    CHECK(!keeper.heard(grant(1, 1), 0, kTiming));  // no peer grants a turn this station gave
    CHECK(!keeper.heard(empty(2, 1), 0, kTiming) && !keeper.heard(empty(1, 2), 0, kTiming));
    CHECK(keeper.state() == TurnState::Granting);
    CHECK(keeper.heard(empty(1, 1), 0, kTiming) && keeper.state() == TurnState::Holding);
    CHECK(!keeper.heard(empty(1, 1), 0, kTiming));

    TurnKeeper callee(DataRole::Receiver);
    CHECK(!callee.heard(grant(2, 1), 0, kTiming));  // no turn is skipped
    CHECK(callee.heard(grant(1, 2), 0, kTiming));   // its first attempt was lost
    CHECK(!callee.heard(grant(1, 2), 0, kTiming) && !callee.heard(grant(1, 1), 0, kTiming));
    CHECK(callee.heard(grant(1, 3), 0, kTiming));
}

ULTRA_TEST(aBurstReadEndsTheGrantsOfItsTurn) {
    TurnKeeper keeper = granted();
    keeper.burstHeard();
    CHECK(keeper.state() == TurnState::Receiving && !keeper.holds());
    constexpr SampleTime kFar = 100 * kSpan;
    CHECK(!keeper.mayGrant(kFar) && !keeper.mayStart(kFar));
    CHECK(keeper.heard(grant(2, 1), 0, kTiming));
}

ULTRA_TEST(aGranteeKeysTwoBurstsInsideTheSpan) {
    TurnKeeper keeper = grantee();
    CHECK(!keeper.holds() && !keeper.mayStart(0) && !keeper.mayGrant(0));
    CHECK(keeper.mayBurst(kSpan - kReserve) && !keeper.mayBurst(kSpan - kReserve + 1));
    keeper.burstTaken();
    CHECK(!keeper.mayDecline(0));  // a turn it began is not empty
    keeper.burstTaken();
    CHECK(!keeper.mayBurst(0));  // never a third
    keeper.advance(kSpan);
    CHECK(keeper.state() == TurnState::Granted);
    keeper.advance(kSpan + 1);
    CHECK(keeper.state() == TurnState::Silent);
    CHECK(keeper.heard(grant(1, 2), 0, kTiming) && keeper.mayBurst(0));
    CHECK(keeper.turn() == 1 && !keeper.mayDecline(0));  // the same batch, never dropped
}

// The granter read a burst and its answers were lost, or it grants again unheard: it listens either
// way, so one more burst fits that attempt's span. Never two, and none behind the last attempt.
ULTRA_TEST(anUnansweredGranteeUsesTheNextAttemptsSpanOnce) {
    constexpr link::NextSpan kNext = link::nextGrantSpan(0, kTiming);
    static_assert(kNext.from > link::grantFence(0, kTiming) + kTiming.grant);
    static_assert(kNext.from + kTiming.burst + kReserve < kNext.until);
    TurnKeeper keeper = grantee();
    keeper.burstTaken();
    keeper.burstTaken();
    keeper.advance(kNext.from - 1);
    CHECK(keeper.state() == TurnState::Silent && !keeper.mayBurst(kNext.from));
    keeper.advance(kNext.from);
    CHECK(keeper.state() == TurnState::Granted && !keeper.holds());
    CHECK(keeper.mayBurst(kNext.until - kReserve) && !keeper.mayBurst(kNext.until - kReserve + 1));
    CHECK(!keeper.mayDecline(kNext.from));
    keeper.burstTaken();
    CHECK(!keeper.mayBurst(kNext.from));
    TurnKeeper answered = keeper;
    answered.acknowledged();
    CHECK(answered.state() == TurnState::Sending);
    keeper.advance(100 * kNext.until);
    CHECK(keeper.state() == TurnState::Silent);
    CHECK(keeper.heard(grant(1, 3), 0, kTiming) && keeper.mayBurst(0));
    keeper.burstTaken();
    keeper.advance(100 * kNext.until);
    CHECK(keeper.state() == TurnState::Silent);
}

ULTRA_TEST(aUsableAckMakesTheGranteeTheSender) {
    TurnKeeper keeper = grantee();
    keeper.acknowledged();  // none of its bursts is out: no ACK can answer one
    CHECK(keeper.state() == TurnState::Granted);
    keeper.burstTaken();
    keeper.advance(kSpan + 1);
    keeper.acknowledged();  // decided late, from inside the span
    CHECK(keeper.state() == TurnState::Sending && keeper.holds());
    keeper.batchDone();
    keeper.grantTaken();
    CHECK(keeper.turn() == 2 && keeper.attempt() == 1);
}

ULTRA_TEST(anEmptyLeavesThePeerTheTurn) {
    TurnKeeper keeper = grantee();
    constexpr SampleTime kReplyBy =
        link::replyNotBefore(0, kTiming.granter_deaf_after) + wire::kMaxAnswerLateness;
    CHECK(keeper.mayDecline(kReplyBy) && !keeper.mayDecline(kReplyBy + 1));
    keeper.emptyTaken();
    CHECK(!keeper.holds() && !keeper.mayStart(100 * kSpan));
    TurnKeeper lost = keeper;  // its Empty was lost: the same turn again, now with data
    CHECK(lost.heard(grant(1, 2), 0, kTiming) && lost.mayBurst(0));
    TurnKeeper data = keeper;
    data.burstHeard();
    CHECK(data.state() == TurnState::Receiving && data.turn() == 2);
    CHECK(keeper.heard(grant(2, 1), 0, kTiming) && keeper.turn() == 2);
}

ULTRA_TEST(aBatchBehindABatchNeedsAGrant) {
    TurnKeeper keeper(DataRole::Sender);
    keeper.batchDone();
    CHECK(!keeper.maySendNext() && keeper.mayGrant(0));  // the peer still listens for turn 0
    keeper.grantTaken();
    keeper.grantSent(0, kTiming);
    CHECK(keeper.heard(empty(1, 1), 0, kTiming) && keeper.maySendNext());
    keeper.sendNext();
    CHECK(keeper.state() == TurnState::Sending && keeper.turn() == 2);
    keeper.batchDone();
    CHECK(!keeper.maySendNext());
}

// The holder and the station that says Empty, side by side: a lost frame sent again changes no
// count, and content starts both anew.
ULTRA_TEST(bothEndsCountTheSameIdleTurns) {
    TurnKeeper holder(DataRole::Sender);
    TurnKeeper other(DataRole::Receiver);
    holder.batchDone();
    CHECK(holder.idleTurns() == 0 && other.idleTurns() == 0);
    const auto exchange = [&](std::uint16_t turn, bool empty_lost) {
        for (const int attempt : {1, 2}) {
            const auto number = static_cast<std::uint8_t>(attempt);
            holder.grantTaken();
            holder.grantSent(0, kTiming);
            CHECK(other.heard(grant(turn, number), 0, kTiming));
            other.emptyTaken();
            if (empty_lost && attempt == 1) continue;
            CHECK(holder.heard(empty(turn, number), 0, kTiming));
            return;
        }
    };
    for (std::uint16_t turn = 1; turn <= 3; ++turn) {
        exchange(turn, turn == 2);
        CHECK(holder.idleTurns() == turn && other.idleTurns() == turn);
    }
    holder.sendNext();
    other.burstHeard();
    CHECK(holder.idleTurns() == 0 && other.idleTurns() == 0);
    holder.batchDone();
    holder.grantTaken();
    holder.grantSent(0, kTiming);
    CHECK(other.heard(grant(5, 1), 0, kTiming));
    other.burstTaken();
    holder.burstHeard();
    CHECK(holder.idleTurns() == 0 && other.idleTurns() == 0);
}

ULTRA_TEST(turnNumbersNeverComeBack) {
    TurnKeeper keeper(DataRole::Sender);
    keeper.batchDone();
    std::uint32_t turns = 0;
    while (keeper.mayGrant(0)) {
        keeper.grantTaken();
        ++turns;
        CHECK(keeper.heard(empty(keeper.turn(), 1), 0, kTiming));
    }
    CHECK(turns == 65535 && keeper.turn() == 65535);
    CHECK(!keeper.maySendNext() && keeper.mayStart(0));  // only the Disconnect is left
}

}  // namespace ultra::session

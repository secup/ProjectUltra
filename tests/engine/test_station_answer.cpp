// An answer past its turn (engine/answer_turn.hpp): an ACK whose frames could no longer reach the
// air within the protocol's answer envelope is dropped, never keyed late; one still in time stays.
// No two-station run makes a transmitter busy over a turn, so the rule is driven directly.

#include <deque>

#include "base/rung.hpp"
#include "check.hpp"
#include "engine/answer_turn.hpp"
#include "wire/ack_word.hpp"
#include "wire/reply_timing.hpp"

namespace ultra::engine {

namespace {

constexpr SampleTime kFrom = 960000;  // the period's start, on the card

audio::KeyingTiming ptt() {
    audio::KeyingTiming keying{};
    keying.method = audio::KeyingMethod::Ptt;
    keying.output_latency = 240;
    keying.command_latency = 240;
    keying.tx_delay = 480;  // the audio follows the key by 240 + 480 - 240
    return keying;
}

audio::KeyingTiming vox() {
    audio::KeyingTiming keying = ptt();
    keying.method = audio::KeyingMethod::Vox;
    keying.vox_attack = 1440;
    return keying;
}

AckJob ackDue(SampleTime not_before) {
    return AckJob{.word = {wire::AckType::Ack, 0, 0, kNoRung, wire::DriveAdvice::Hold, 0},
                  .key = 0x1234,
                  .not_before = not_before};
}

// The earliest an ACK may be due and still key from kFrom: its turn's end is the soonest frame.
SampleTime earliestDue(const audio::KeyingTiming& keying) {
    return soonestFrameStart(keying, kFrom) - wire::kMaxAnswerLateness;
}

void checkEdge(const audio::KeyingTiming& keying) {
    std::deque<AckJob> on_time{ackDue(earliestDue(keying))};
    dropLateAcks(on_time, keying, kFrom);
    CHECK(on_time.size() == 1);  // the turn's last sample keys
    std::deque<AckJob> late{ackDue(earliestDue(keying) - 1)};
    dropLateAcks(late, keying, kFrom);
    CHECK(late.empty());  // one sample later it is past
}

}  // namespace

ULTRA_TEST(theSoonestFrameFollowsTheKeyLeadInAndOutputLatency) {
    CHECK(keyLead(ptt()) == 480);
    CHECK(soonestFrameStart(ptt(), kFrom) == kFrom + 480 + 240);
    // A PTT relay faster than the card's latency adds nothing.
    audio::KeyingTiming fast = ptt();
    fast.output_latency = 960;
    CHECK(keyLead(fast) == 0 && soonestFrameStart(fast, kFrom) == kFrom + 960);
    CHECK(keyLead(vox()) == 0);
    CHECK(soonestFrameStart(vox(), kFrom) == kFrom + 1440 + kVoxLeadInMargin + 240);
}

ULTRA_TEST(anAckPastItsTurnIsDroppedAndOneInTimeStays) {
    checkEdge(ptt());
    checkEdge(vox());
}

ULTRA_TEST(lateAcksAheadOfOneInTimeGoAndTheRestStay) {
    const SampleTime earliest = earliestDue(ptt());
    std::deque<AckJob> acks{ackDue(earliest - 100), ackDue(earliest - 1), ackDue(earliest),
                            ackDue(earliest - 5)};
    dropLateAcks(acks, ptt(), kFrom);
    // The head in time stops the sweep: what follows keys or is judged in its own period.
    CHECK(acks.size() == 2 && acks.front().not_before == earliest);
}

ULTRA_TEST(theFirstPlayablePeriodIsTheCallbacksNotTheLookaheads) {
    // Codex on dc35f64b: Threads hands a job over two periods ahead of the card cursor its step
    // read, and the callback at that cursor may take it; Inline's step runs before its period.
    constexpr SampleTime kPeriod = 480;
    CHECK(firstPlayableStart(Threading::Threads, kFrom + 2 * kPeriod, kPeriod) == kFrom);
    CHECK(firstPlayableStart(Threading::Inline, kFrom + kPeriod, kPeriod) == kFrom);
    // Codex's case: due 888720 on the PTT test radio (K = 720), its turn ends at 960720, which
    // the callback at the cursor 960000 still meets: kept. Judged from the lookahead's last
    // period (960480) it was dropped one period early.
    const SampleTime due = kFrom + 720 - wire::kMaxAnswerLateness;
    std::deque<AckJob> threaded{ackDue(due)};
    CHECK(nextAnswer(threaded, ptt(), firstPlayableStart(Threading::Threads, kFrom + 960, 480),
                     kFrom + 960, true) == AnswerStep::Key);
    std::deque<AckJob> late{ackDue(due - 1)};
    CHECK(nextAnswer(late, ptt(), kFrom, kFrom + 960, true) == AnswerStep::None && late.empty());
}

ULTRA_TEST(lateAnswersGoBeforePlayoutIsAskedAndTheNextWaitsForIt) {
    // An expired Close and an expired ACK ahead of a Close in time, the transmitter busy: the two
    // go at once, the third waits; once Playout is free it keys, exactly once.
    const SampleTime earliest = earliestDue(ptt());
    AckJob close = ackDue(earliest);
    close.word.type = wire::AckType::Close;
    AckJob stale_close = close;
    stale_close.not_before = earliest - 1;
    std::deque<AckJob> acks{stale_close, ackDue(earliest - 2), close};
    CHECK(nextAnswer(acks, ptt(), kFrom, kFrom + 480, false) == AnswerStep::Wait);
    CHECK(acks.size() == 1 && acks.front().word.type == wire::AckType::Close);
    CHECK(nextAnswer(acks, ptt(), kFrom, kFrom + 480, true) == AnswerStep::Key);
    acks.pop_front();  // the caller keys the head it was told to
    CHECK(nextAnswer(acks, ptt(), kFrom, kFrom + 480, true) == AnswerStep::None);
    // All expired and busy: the queue empties all the same.
    std::deque<AckJob> stale{ackDue(earliest - 1), stale_close};
    CHECK(nextAnswer(stale, ptt(), kFrom, kFrom + 480, false) == AnswerStep::None);
    CHECK(stale.empty());
    // A head in time but not due by this period's horizon waits.
    std::deque<AckJob> early{ackDue(kFrom + SampleTime{100} * 480)};
    CHECK(nextAnswer(early, ptt(), kFrom, kFrom + 480, true) == AnswerStep::Wait);
    CHECK(early.size() == 1);
}

}  // namespace ultra::engine

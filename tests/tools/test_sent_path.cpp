#include <cstdint>
#include <initializer_list>
#include <span>
#include <stdexcept>
#include <string>

#include "check.hpp"
#include "link/turns.hpp"
#include "transfer_sweep/sent_path.hpp"
#include "transfer_sweep/trace.hpp"
#include "wire/ack_word.hpp"

namespace ultra::sweep {
namespace {

using engine::CallTrace;
using engine::TraceDisposition;
using engine::TraceKind;

// Only the path evidence. A burst and its verdict occupy successive sample times.
CallTrace row(TraceKind kind, std::uint32_t turn) {
    CallTrace result{};
    result.kind = kind;
    result.call = 7;
    result.turn = turn;
    result.at = 2 * turn + (kind == TraceKind::DataKeyDown ? 0 : 1);
    return result;
}

CallTrace burst(std::uint32_t turn, std::uint8_t rung, std::uint8_t epoch = 0) {
    auto sent = row(TraceKind::DataKeyDown, turn);
    sent.rung = RungCode{rung};
    sent.epoch = epoch;
    return sent;
}

CallTrace reply(std::uint32_t turn, TraceDisposition disposition, std::uint8_t rung = 0) {
    auto verdict = row(TraceKind::AckDisposition, turn);
    verdict.disposition = disposition;
    verdict.word_set = disposition == TraceDisposition::Applied ||
                       disposition == TraceDisposition::Closed || rung != 0;
    verdict.word.type =
        disposition == TraceDisposition::Closed ? wire::AckType::Close : wire::AckType::Ack;
    verdict.word.rung = RungCode{rung};
    return verdict;
}

CallTrace move(std::uint32_t turn, std::uint8_t requested, std::uint8_t after, std::uint8_t epoch,
               link::MoveCause cause = link::MoveCause::Command) {
    auto recut = row(TraceKind::Recut, turn);
    recut.cause = cause;
    recut.requested = RungCode{requested};
    recut.flag = requested == after;
    recut.rung = RungCode{after};
    recut.epoch = epoch;
    return recut;
}

bool rejected(std::initializer_list<CallTrace> records) {
    try {
        (void)sentPath(records);
    } catch (const std::runtime_error&) {
        return true;
    }
    return false;
}

std::string pathOf(std::initializer_list<CallTrace> records) {
    return sentPath(records);
}

}  // namespace

ULTRA_TEST(theSenderPathNeedsMatchingPublicDataReports) {
    using Kind = engine::StationEventKind;
    auto data = burst(1, 3);
    data.count = 6;
    const auto trace = std::span{&data, 1};
    engine::StationEvent events[2]{};
    events[0].kind = Kind::FrameSent;  // control
    auto& report = events[1];
    report.kind = Kind::FrameSent;
    report.at = data.at;
    report.data_rung = data.rung;
    report.data_frames = data.count;
    const auto disagrees = [&] {
        try {
            (void)checkedPath(trace, events);
        } catch (const std::runtime_error&) {
            return true;
        }
        return false;
    };
    CHECK(checkedPath(trace, events) == "3x1");
    ++report.at;
    CHECK(disagrees());
    report.at = data.at;
    report.data_rung = RungCode{4};
    CHECK(disagrees());
    report.data_rung = data.rung;
    --report.data_frames;
    CHECK(disagrees());
    report.data_frames = 0;
    CHECK(disagrees());
    report.data_frames = data.count;
    events[0] = report;
    CHECK(disagrees());
}

// Two first bursts nobody answered, then the full Connect's own setup and its bursts.
ULTRA_TEST(aFullConnectStartsANewCallOnlyAfterUnansweredFirstBursts) {
    auto next = burst(3, 1);
    ++next.call;
    CHECK(pathOf({burst(1, 4), reply(1, TraceDisposition::Missed), burst(2, 4),
                  reply(2, TraceDisposition::Missed), next}) == "4x2 connect 1x1");
    CHECK(rejected({burst(1, 4), reply(1, TraceDisposition::Applied), burst(2, 4),
                    reply(2, TraceDisposition::Missed), next}));
    ++next.turn;
    CHECK(rejected({burst(1, 4), reply(1, TraceDisposition::Missed), burst(2, 4),
                    reply(2, TraceDisposition::Missed), next}));
}

ULTRA_TEST(theSenderPathCountsOnlyReportedBurstsAndLabelsBothDirections) {
    const auto records = {burst(1, 3),
                          reply(1, TraceDisposition::Applied),
                          burst(2, 3),
                          reply(2, TraceDisposition::Applied, 4),
                          row(TraceKind::Acknowledged, 2),
                          move(2, 4, 4, 1),
                          burst(3, 4, 1),
                          reply(3, TraceDisposition::Missed),
                          burst(4, 4, 1),
                          reply(4, TraceDisposition::Missed),
                          move(4, 3, 3, 2, link::MoveCause::Unheard),
                          burst(5, 3, 2),
                          reply(5, TraceDisposition::Applied, 2),
                          move(5, 2, 2, 2)};
    CHECK(sentPath(records) == "3x2 command 4x2 local 3x1");
}

ULTRA_TEST(aSenderCanReturnSeveralRungsOnProbation) {
    // Even a refused word naming the destination does not make the return a command.
    for (const auto& answer :
         {reply(3, TraceDisposition::Unusable), reply(3, TraceDisposition::Unusable, 2),
          reply(3, TraceDisposition::OwnRung, 10)}) {
        const auto records = {
            burst(1, 2),     reply(1, TraceDisposition::Applied, 10),    move(1, 10, 10, 1),
            burst(2, 10, 1), reply(2, TraceDisposition::Missed),         burst(3, 10, 1),
            answer,          move(3, 2, 2, 2, link::MoveCause::Unheard), burst(4, 2, 2)};
        CHECK(sentPath(records) == "2x1 command 10x2 local 2x1");
    }
}

// The sender's own step down takes two unheard turns in a row at the rung: one is refused, on
// probation too, and so are two with an answer between them or a change before the second. A
// refused re-cut keeps the count: the next unheard turn may step down.
ULTRA_TEST(anUnheardMoveTakesTwoUnheardTurnsAtTheRung) {
    constexpr auto kUnheard = link::MoveCause::Unheard;
    const auto missed = [](std::uint32_t turn) { return reply(turn, TraceDisposition::Missed); };
    const auto up = reply(1, TraceDisposition::Applied, 4);
    CHECK(rejected({burst(1, 3), up, move(1, 4, 4, 1), burst(2, 4, 1), missed(2),
                    move(2, 3, 3, 2, kUnheard), burst(3, 3, 2)}));
    CHECK(rejected({burst(1, 4), missed(1), burst(2, 4), reply(2, TraceDisposition::Applied),
                    burst(3, 4), missed(3), move(3, 3, 3, 1, kUnheard), burst(4, 3, 1)}));
    CHECK(rejected({burst(1, 4), missed(1), burst(2, 4), missed(2), move(2, 3, 3, 1, kUnheard),
                    burst(3, 3, 1), missed(3), move(3, 2, 2, 1, kUnheard), burst(4, 2, 1)}));
    CHECK(pathOf({burst(1, 4), missed(1), burst(2, 4), missed(2), move(2, 3, 4, 0, kUnheard),
                  burst(3, 4), missed(3), move(3, 3, 3, 1, kUnheard), burst(4, 3, 1)}) ==
          "4x3 local 3x1");
}

ULTRA_TEST(aRefusedRecutKeepsTheRunAndADownCommandIsNotLocal) {
    const auto records = {burst(1, 13),  reply(1, TraceDisposition::Applied, 7), move(1, 7, 13, 0),
                          burst(2, 13),  reply(2, TraceDisposition::Applied, 5), move(2, 5, 5, 1),
                          burst(3, 5, 1)};
    CHECK(sentPath(records) == "13x2 command 5x1");
}

ULTRA_TEST(anUnheardTurnCanStepDownWithinTheSameEpoch) {
    const auto records = {burst(1, 3),
                          reply(1, TraceDisposition::Missed),
                          burst(2, 3),
                          reply(2, TraceDisposition::Missed),
                          move(2, 2, 2, 0, link::MoveCause::Unheard),
                          burst(3, 2)};
    CHECK(sentPath(records) == "3x2 local 2x1");
}

// A frame's spent sends step the sender down one rung after an applied answer, with no command or
// past a refused one, across an epoch or within it; refused itself, it keeps the rung.
ULTRA_TEST(spentSendsAreALocalMoveAfterAnAppliedAnswer) {
    constexpr auto kSpent = link::MoveCause::SendsSpent;
    constexpr auto kApplied = TraceDisposition::Applied;
    const auto hold = reply(1, kApplied);
    CHECK(pathOf({burst(1, 4), hold, move(1, 3, 3, 1, kSpent), burst(2, 3, 1)}) == "4x1 local 3x1");
    CHECK(pathOf({burst(1, 2), hold, move(1, 1, 1, 0, kSpent), burst(2, 1)}) == "2x1 local 1x1");
    CHECK(pathOf({burst(1, 4), hold, move(1, 3, 4, 0, kSpent), burst(2, 4)}) == "4x2");
    CHECK(pathOf({burst(1, 3), reply(1, kApplied, 5), move(1, 2, 2, 0, kSpent), burst(2, 2)}) ==
          "3x1 local 2x1");
    CHECK(rejected({burst(1, 4), hold, move(1, 3, 3, 1), burst(2, 3, 1)}));
    CHECK(rejected({burst(1, 4), hold, move(1, 3, 3, 1, link::MoveCause::Unheard)}));
    CHECK(rejected({burst(1, 4), hold, move(1, 2, 2, 1, kSpent), burst(2, 2, 1)}));
    CHECK(rejected({burst(1, 4), hold, move(1, 5, 5, 1, kSpent), burst(2, 5, 1)}));
    CHECK(rejected({burst(1, 4), hold, move(1, 3, 3, 1, kSpent), burst(2, 3, 2)}));
    auto causeless = move(1, 3, 3, 1, kSpent);
    causeless.cause.reset();
    CHECK(rejected({burst(1, 4), hold, causeless, burst(2, 3, 1)}));
}

ULTRA_TEST(theSenderPathPreservesTimeoutsAndTerminalBursts) {
    const auto setup = {row(TraceKind::KeyedSpan, 0)};
    CHECK(sentPath({}).empty() && sentPath(setup).empty());
    const auto open = {burst(1, 3)};
    CHECK(sentPath(open) == "3x1");
    for (const auto fate : {TraceDisposition::Closed, TraceDisposition::Expired,
                            TraceDisposition::Pending, TraceDisposition::Cancelled}) {
        const auto records = {burst(1, 3), reply(1, fate)};
        CHECK(sentPath(records) == "3x1");
        CHECK(rejected({burst(1, 3), reply(1, fate), burst(2, 3)}));
    }
}

ULTRA_TEST(theSenderPathRejectsMissingConflictingAndOutOfOrderEvidence) {
    const auto first = burst(1, 3);
    const auto up = reply(1, TraceDisposition::Applied, 4);
    const auto recut = move(1, 4, 4, 1);
    const auto next = burst(2, 4, 1);
    CHECK(rejected({up, recut, next}));
    CHECK(rejected({first, next}));
    CHECK(rejected({first, reply(1, TraceDisposition::Applied), next}));
    CHECK(rejected({first, up, next}));
    CHECK(rejected({first, recut, up, next}));
    CHECK(rejected({first, up, up, recut, next}));
    CHECK(rejected({first, up, recut, recut, next}));
    CHECK(rejected({first, up, move(1, 4, 3, 0), next}));
    CHECK(rejected({first, up, move(1, 5, 5, 1), next}));
    CHECK(rejected({first, up, recut, burst(2, 3)}));
    CHECK(rejected({first, up, recut, burst(2, 4, 0)}));
    CHECK(rejected({burst(1, 3, engine::kTraceUnsetEpoch)}));
    CHECK(rejected({first, up, move(1, 4, 4, engine::kTraceUnsetEpoch)}));
    CHECK(rejected({first, reply(1, TraceDisposition::Missed), recut, next}));
    CHECK(rejected({first, reply(1, TraceDisposition::OwnRung, 2), move(1, 2, 2, 0)}));
    auto no_word = up;
    no_word.word_set = false;
    CHECK(rejected({first, no_word, recut, next}));
}

ULTRA_TEST(eachSenderMoveBelongsToOneCallAndTurn) {
    const auto first = burst(1, 3);
    const auto up = reply(1, TraceDisposition::Applied, 4);
    const auto recut = move(1, 4, 4, 1);
    const auto next = burst(2, 4, 1);
    auto foreign = recut;
    ++foreign.at;
    CHECK(rejected({first, up, foreign, next}));
    foreign = up;
    ++foreign.call;
    CHECK(rejected({first, foreign, recut, next}));
    foreign = recut;
    ++foreign.call;
    CHECK(rejected({first, up, foreign, next}));
    foreign = next;
    ++foreign.call;
    CHECK(rejected({first, up, recut, foreign}));
    CHECK(rejected({first, reply(2, TraceDisposition::Applied, 4), recut, next}));
    CHECK(rejected({first, up, move(2, 4, 4, 1), next}));
    CHECK(rejected({first, up, recut, burst(3, 4, 1)}));
}

}  // namespace ultra::sweep

#include <cstddef>
#include <cstdint>
#include <vector>

#include "check.hpp"
#include "link/arq.hpp"
#include "sweep_common/stations.hpp"
#include "transfer_sweep/ack_claims.hpp"

namespace ultra::sweep {

namespace {

using engine::CallTrace;
using engine::TraceKind;

CallTrace event(TraceKind kind, SampleTime at) {
    CallTrace row{};
    row.kind = kind;
    row.at = at;
    row.turn = 1;
    return row;
}

CallTrace range(TraceKind kind, SampleTime at, std::uint32_t offset, std::uint32_t length) {
    auto row = event(kind, at);
    row.offset = offset;
    row.length = length;
    return row;
}

struct Exchange {
    std::vector<CallTrace> tx;
    std::vector<CallTrace> rx;
    SentData data;

    void send(std::uint8_t epoch, std::uint32_t offset, std::uint32_t length) {
        auto burst = event(TraceKind::DataKeyDown, 30);
        burst.epoch = epoch;
        auto frame = range(TraceKind::Member, 30, offset, length);
        frame.seq = static_cast<std::uint32_t>(data.members.size());
        data.members.push_back({tx.size(), tx.size() + 1, 10, 30, false});
        tx.push_back(burst);
        tx.push_back(frame);
    }

    void reply(SampleTime begin, wire::AckWord word) {
        auto key = event(TraceKind::KeyedSpan, begin + 5);
        key.begin = begin;
        key.key = engine::TraceKey::Ack;
        rx.push_back(key);
        auto sent = event(TraceKind::AckSent, key.at);
        sent.word_set = true;
        sent.word = word;
        rx.push_back(sent);
    }

    void apply(wire::AckWord word) {
        auto verdict = event(TraceKind::AckDisposition, 100);
        verdict.word_set = true;
        verdict.word = word;
        verdict.disposition = engine::TraceDisposition::Applied;
        tx.push_back(verdict);
    }

    AckChecks check() const { return checkAcks({{tx}, {rx}, 1000, 1.0}, data); }
};

wire::AckWord cumulative(std::uint8_t group) {
    wire::AckWord word{};
    word.group = group;
    return word;
}

}  // namespace

// Neither a later acceptance nor a Covered record supplies the missing byte. An ACK the
// sender missed is checked too, even with no newly acknowledged ranges at the sender.
ULTRA_TEST(aClaimRequiresEveryStreamByteBeforeTheKey) {
    Exchange call;
    call.send(0, 0, 16);
    call.rx.push_back(range(TraceKind::Accepted, 40, 0, 7));
    call.rx.push_back(range(TraceKind::Accepted, 41, 8, 8));
    call.rx.push_back(range(TraceKind::Covered, 42, 0, 16));
    call.rx.push_back(range(TraceKind::Accepted, 51, 7, 1));
    call.reply(50, cumulative(1));
    CHECK(call.check().false_ack_s.has_value());
    call.rx[3].at = 50;
    CHECK(call.check().false_ack_s.has_value());
    call.rx[3].at = 49;
    const auto result = call.check();
    CHECK(!result.false_ack_s && result.claims.size() == 1 && result.claims.front().valid);
}

ULTRA_TEST(aSelectiveClaimCanCrossAHoleButCannotInventAFrame) {
    Exchange call;
    call.send(0, 0, 10);
    call.send(0, 10, 10);
    auto word = cumulative(0);
    word.frame_mask = 2;
    call.reply(50, word);
    CHECK(call.check().false_ack_s.has_value());
    call.rx.insert(call.rx.begin(), range(TraceKind::Accepted, 40, 10, 10));
    CHECK(!call.check().false_ack_s);
    call.rx.back().word.frame_mask = 4;
    CHECK(call.check().false_ack_s.has_value());
    call.rx.back().word.frame_mask = 1;
    CHECK(call.check().false_ack_s.has_value());
    call.rx.back().word = cumulative(2);
    CHECK(call.check().false_ack_s.has_value());
}

// Only a unique keyed copy of the same word in this turn can justify a sender verdict.
ULTRA_TEST(aWordWithNoOriginOrTwoOriginsFails) {
    Exchange call;
    call.send(0, 0, 10);
    call.rx.push_back(range(TraceKind::Accepted, 40, 0, 10));
    call.apply(cumulative(1));
    CHECK(call.check().false_ack_s.has_value());
    call.reply(50, cumulative(1));
    CHECK(!call.check().false_ack_s);
    call.tx.back().disposition = engine::TraceDisposition::OwnRung;
    call.tx.back().word.drive = wire::DriveAdvice::Down;
    CHECK(call.check().false_ack_s.has_value());
    call.tx.back().word = cumulative(1);
    CHECK(!call.check().false_ack_s);
    call.reply(70, cumulative(1));
    CHECK(call.check().false_ack_s.has_value());
    call.tx.back().at = 60;
    CHECK(!call.check().false_ack_s);
    call.rx.erase(call.rx.begin() + 1);
    CHECK(call.check().false_ack_s.has_value());
}

ULTRA_TEST(onlyThisWordsClaimsMayAppearAsNewlyAcknowledged) {
    Exchange call;
    call.send(0, 0, 12);
    call.send(0, 12, 12);
    call.rx.push_back(range(TraceKind::Accepted, 40, 0, 24));
    call.reply(50, cumulative(1));
    call.apply(cumulative(1));
    call.tx.push_back(range(TraceKind::Acknowledged, 100, 12, 12));
    CHECK(call.check().false_ack_s.has_value());
    call.tx.back().offset = 0;
    CHECK(!call.check().false_ack_s);
    call.tx.back().turn = 2;
    CHECK(call.check().false_ack_s.has_value());
    call.tx.erase(call.tx.end() - 2);
    CHECK(call.check().false_ack_s.has_value());
}

ULTRA_TEST(theGroupWrapsAndANewEpochAbandonsHoles) {
    Exchange call;
    for (std::uint32_t i = 0; i < 65; ++i)
        call.send(0, i, 1);
    call.rx.push_back(range(TraceKind::Accepted, 40, 0, 64));
    call.reply(50, cumulative(0));
    CHECK(!call.check().false_ack_s);
    call.rx.back().word.group = 1;
    CHECK(call.check().false_ack_s.has_value());
    call.rx.back().word.group = 0;
    // The hole at byte 64 belongs to the previous epoch. This word leaves it open.
    call.send(1, 65, 2);
    auto word = cumulative(2);
    word.move_epoch = 1;
    call.reply(70, word);
    CHECK(call.check().false_ack_s.has_value());
    call.rx.insert(call.rx.begin() + 3, range(TraceKind::Accepted, 60, 65, 2));
    CHECK(!call.check().false_ack_s);
    call.rx.back().word.move_epoch = 2;
    CHECK(call.check().false_ack_s.has_value());
}

ULTRA_TEST(anAckMustFitBetweenStationsOnTheAirClock) {
    Exchange call;
    call.send(0, 0, 10);
    call.rx.push_back(range(TraceKind::Accepted, 40, 0, 10));
    call.reply(95, cumulative(1));
    call.apply(cumulative(1));
    AuditCall trace{{call.tx}, {call.rx}, 1000, 1.0};
    CHECK(!checkAcks(trace, call.data).false_ack_s);
    // Both clocks say 100. The slow receiver finishes after the sender applied the word.
    trace.receiver.clock_ppm = -50;
    CHECK(checkAcks(trace, call.data).false_ack_s.has_value());
    trace.receiver.clock_ppm = 50;
    CHECK(!checkAcks(trace, call.data).false_ack_s);
    trace.elapsed_s = airSeconds(99, 50);
    const auto cutoff = checkAcks(trace, call.data);
    CHECK(cutoff.claims.empty() && !cutoff.false_ack_s);
}

ULTRA_TEST(theReceiverMaskAndCumulativePointAgreeWithTheAudit) {
    Exchange call;
    link::ArqReceiver receiver;
    call.send(0, 0, 10);
    call.send(0, 10, 10);
    CHECK(receiver.receive(1, {10, std::vector<std::uint8_t>(10)}));
    call.rx.push_back(range(TraceKind::Accepted, 40, 10, 10));
    call.reply(50, receiver.ack(kNoRung, wire::DriveAdvice::Hold));
    CHECK(receiver.receive(0, {0, std::vector<std::uint8_t>(10)}));
    call.rx.push_back(range(TraceKind::Accepted, 60, 0, 10));
    const auto word = receiver.ack(kNoRung, wire::DriveAdvice::Hold);
    call.reply(70, word);
    call.apply(word);
    CHECK(!call.check().false_ack_s);
    call.rx.front().length = 9;
    CHECK(call.check().false_ack_s.has_value());
}

}  // namespace ultra::sweep

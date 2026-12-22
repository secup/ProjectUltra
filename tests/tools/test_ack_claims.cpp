#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <stdexcept>
#include <vector>

#include "check.hpp"
#include "link/arq.hpp"
#include "sweep_common/stations.hpp"
#include "tools/live_call.hpp"
#include "tools/raw_stream.hpp"
#include "transfer_sweep/ack_claims.hpp"
#include "transfer_sweep/cells.hpp"
#include "transfer_sweep/run.hpp"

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
        frame.seq = static_cast<std::uint32_t>(data.planned.size());
        data.planned.push_back({tx.size(), tx.size() + 1, 30, true});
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

    AckChecks check() const { return checkAcks({{tx}, {rx}, rawStream(1000), 1.0}, data); }
};

bool invalidHistory(const Exchange& call) {
    try {
        (void)call.check();
    } catch (const std::invalid_argument&) {
        return true;
    }
    return false;
}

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

ULTRA_TEST(aDeliveryRequiresTheSameCompleteStreamOnBothCards) {
    // A two-byte file with an eight-byte header, after the 18-byte callsign.
    const std::array tx{range(TraceKind::Acknowledged, 50, 0, 20),
                        range(TraceKind::Acknowledged, 70, 19, 9)};
    std::array rx{range(TraceKind::Covered, 45, 18, 10), range(TraceKind::Covered, 60, 0, 18)};
    AuditCall call{{tx}, {rx}, rawStream(2, DataSetup::Short), airSeconds(70, 0)};
    CHECK(completeDelivery(call));
    call.elapsed_s = airSeconds(69, 0);
    CHECK(!completeDelivery(call));
    call.elapsed_s = airSeconds(70, 0);
    --rx.back().length;
    CHECK(!completeDelivery(call));
    ++rx.back().length;
    call.stream.setup = DataSetup::Full;
    CHECK(!completeDelivery(call));
}

ULTRA_TEST(aShortAckNeedsTheCallsignsProofOnceItArrivedAndClaimsNothingBefore) {
    Exchange call;
    call.send(0, 0, 30);
    call.rx.push_back(range(TraceKind::Accepted, 35, 0, 18));
    call.reply(50, cumulative(0));
    AuditCall audit{{call.tx}, {call.rx}, rawStream(24, DataSetup::Short), 1.0};
    CHECK(checkAcks(audit, call.data).false_ack_s.has_value());
    audit.identified = CallerProof{51, false};  // inside the ACK, before its FrameSent report
    CHECK(checkAcks(audit, call.data).false_ack_s.has_value());
    audit.identified = CallerProof{49, false};
    CHECK(!checkAcks(audit, call.data).false_ack_s);
    audit.identified.reset();
    --call.rx.front().length;  // a byte short: the word owns to the hole at offset zero
    CHECK(!checkAcks(audit, call.data).false_ack_s);
    call.rx.push_back(range(TraceKind::Accepted, 70, 17, 1));
    audit.receiver.records = call.rx;
    audit.identified = CallerProof{60, false};  // accepted before the last byte came
    CHECK(checkAcks(audit, call.data).false_ack_s.has_value());
    audit.identified = CallerProof{70, false};  // the same step
    CHECK(!checkAcks(audit, call.data).false_ack_s);
    Exchange claimed;
    claimed.send(0, 0, 30);
    claimed.reply(50, cumulative(1));
    audit = {{claimed.tx}, {claimed.rx}, rawStream(24, DataSetup::Short), 1.0};
    CHECK(checkAcks(audit, claimed.data).false_ack_s.has_value());
    audit = {{call.tx}, {call.rx}, rawStream(24, DataSetup::Full), 1.0};
    CHECK(!checkAcks(audit, call.data).false_ack_s);
}

// A later attempt may make an unplayed reservation claimable. It cannot change
// the range, justify an earlier ACK or erase an earlier transmission.
ULTRA_TEST(aReservedSlotNeedsAnAttemptBeforeItsSelectiveAck) {
    Exchange call;
    call.send(0, 0, 10);
    call.send(0, 10, 10);
    call.data.planned.back().started = false;
    call.rx.push_back(range(TraceKind::Accepted, 40, 10, 10));
    auto word = cumulative(0);
    word.frame_mask = 2;
    call.reply(50, word);
    call.send(0, 10, 10);
    call.tx.back().seq = 1;
    call.data.planned.back().end = 60;
    call.reply(70, word);
    const auto checks = call.check();
    CHECK(checks.claims.size() == 2);
    if (checks.claims.size() != 2) return;
    CHECK(!checks.claims[0].valid && checks.claims[1].valid);
    call.data.planned[1].started = true;
    call.data.planned.back().started = false;
    CHECK(!call.check().false_ack_s);
}

ULTRA_TEST(aStopCannotExcuseASequenceGapOrAChangedReservation) {
    Exchange call;
    call.send(0, 0, 10);
    call.data.planned.back().started = false;
    call.send(1, 10, 10);
    call.reply(50, cumulative(0));
    CHECK(!invalidHistory(call));
    call.tx.back().seq = 2;
    CHECK(invalidHistory(call));
    call.tx.back().seq = 0;
    CHECK(invalidHistory(call));
    call.tx[2].epoch = 0;
    CHECK(invalidHistory(call));
    call.tx.back().offset = 0;
    CHECK(!invalidHistory(call));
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
    AuditCall trace{{call.tx}, {call.rx}, rawStream(1000), 1.0};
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

namespace {

bool sentFile(engine::StationCore& core) {
    bool sent = false;
    std::array<engine::StationEvent, 16> events{};
    while (const auto n = core.poll(events))
        for (const auto& e : std::span(events).first(n))
            if (e.kind == engine::StationEventKind::FileSent) sent = true;
    return sent;
}

std::vector<CallTrace> recordsOf(engine::StationCore& core, std::size_t capacity) {
    std::vector<CallTrace> records(capacity);
    records.resize(core.takeTraces(records));
    CHECK(!core.traceOverflowed());
    return records;
}

void checkRecut(const AuditCall& call, const SentData& data) {
    const auto sender = call.sender.records;
    CHECK(!data.members.empty());
    if (data.members.empty()) return;
    const auto burst = data.members.front().burst;
    const auto complete = std::count_if(data.members.begin(), data.members.end(),
                                        [burst](const auto& slot) { return slot.burst == burst; });
    // 1,024 bytes at rung 4 are seven frames: the stopped burst is a tail of 7 to 13 slots
    // (link.md, The tail).
    CHECK(complete == 4 && sender[burst].count >= 7 && sender[burst].count <= 13);
    CHECK(std::any_of(sender.begin(), sender.end(), [](const CallTrace& row) {
        return row.kind == TraceKind::KeyedSpan && row.key == engine::TraceKey::Data &&
               row.begin == row.at;
    }));
    // Seven distinct sequences fill thirteen slots. Repeats reserve no extra numbers.
    const auto& last = data.members.back();
    CHECK(sender[last.burst].epoch == 1 && sender[last.burst].rung == RungCode{5});
    CHECK(sender[last.burst + 1].seq == 7);
    const auto acks = checkAcks(call, data);
    CHECK(!acks.false_ack_s && acks.claims.size() == 2);
    if (!acks.claims.empty())
        CHECK(call.receiver.records[acks.claims.front().record].word.group == 5);
}

}  // namespace

// A stopped burst reserves all its slots. The receiver can still recover a member
// cut short by the stop. Its command re-cuts the rest under the next epoch.
ULTRA_ISOLATED_TEST(aStoppedBurstKeepsItsSequenceNumbersAcrossARecut) {
    if (skipLiveCall()) return;
    constexpr std::uint64_t kSeed = 1001;
    TransferCell cell;
    cell.paths[0].snr_db = cell.paths[1].snr_db = 25;
    cell.first_rung = RungCode{4};
    const auto configs = configsOf(cell, 2);
    auto tx = stationSettings(kSceneCallsigns[0], configs[0], kSeed);
    auto rx = stationSettings(kSceneCallsigns[1], configs[1], kSeed + 0x5EED);
    tx.trace_capacity = rx.trace_capacity = 4096;
    tx.data_rung = rx.data_rung = cell.first_rung;
    tx.short_attempts = cell.short_attempts[0];  // the cell's call, as stationsOf keys it
    rx.short_attempts = cell.short_attempts[1];
    tx.render_costs.stall = engine::RenderStall{.burst = 0, .frame = 5, .cost = samplesOf(10)};
    rx.scripted_ofdm_wishes = {{1, RungCode{5}}};
    Station a(tx);
    Station b(rx);
    const auto file = callFile(1024, kSeed, 0);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(rx.callsign));
    std::array<sim::CardClient*, 2> clients{&a, &b};
    auto air = airOf(cell, clients, kSeed);
    bool delivered = false;
    while (!delivered && air.now() < samplesOf(300)) {
        air.run(samplesOf(0.1));
        delivered = sentFile(a.core);
        sentFile(b.core);
    }
    std::vector<std::uint8_t> taken;
    CHECK(delivered && b.core.takeFile(taken) && taken == file);
    const auto sender = recordsOf(a.core, tx.trace_capacity);
    const auto receiver = recordsOf(b.core, rx.trace_capacity);
    const AuditCall call{
        {sender}, {receiver}, encodedLayout(file, DataSetup::Full), airSeconds(air.now(), 0)};
    const auto limits = ceilingsOf(cell);
    CHECK(limits.has_value());
    if (!limits) return;
    checkRecut(call, sentData(call, delivered, *limits));
}

}  // namespace ultra::sweep

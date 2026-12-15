#include <sstream>
#include <string>
#include <vector>

#include "check.hpp"
#include "rx/rx_event.hpp"
#include "transfer_sweep/trace.hpp"
#include "transfer_sweep/trace_index.hpp"

namespace ultra::sweep {

namespace {

using Event = engine::CallTrace;
using Kind = engine::TraceKind;
using Verdict = engine::TraceDisposition;

// A and B have different generations and local counters. Two slots send
// the same frame. A's window need not have heard the ACK B sent.
CallLog oneTurn(Verdict verdict) {
    CallLog log;
    log.clock = {1.0, 0.0, 128.0};
    Event key{};
    key.kind = Kind::DataKeyDown;
    key.turn = 6;
    key.call = 2;
    key.at = 300;
    key.chirp_at = 100;
    key.count = 2;
    key.rung = {7};
    key.epoch = 0;
    key.flag = true;
    Event member{};
    member.call = 2;
    member.kind = Kind::Member;
    member.at = key.at;
    member.turn = key.turn;
    member.seq = 65536;
    member.length = 13;
    log.sender = {key, member};
    member.slot = 1;
    member.flag = true;
    log.sender.push_back(member);
    Event ack{};
    ack.call = 2;
    ack.kind = Kind::AckDisposition;
    ack.at = 400;
    ack.turn = key.turn;
    ack.disposition = verdict;
    ack.word_set = verdict == Verdict::Applied || verdict == Verdict::OwnRung;
    log.sender.push_back(ack);
    return log;
}

Event covered(Kind kind, std::uint32_t offset, std::uint32_t length) {
    Event e{};
    e.kind = kind;
    e.offset = offset;
    e.length = length;
    const bool sender = kind == Kind::Acknowledged;
    e.call = sender ? 2 : 1;
    e.turn = sender ? 6 : 0;
    e.rx_burst = sender ? 0 : 3;
    e.at = sender ? 400 : 290;
    return e;
}

void receive(CallLog& log) {
    Event closed{};
    closed.call = 1;
    closed.kind = Kind::Settled;
    closed.at = 310;
    closed.rx_burst = 3;
    closed.chirp_at = 121;
    closed.read_rung = {7};
    closed.count = 1;
    closed.failed = 1;
    Event ack{};
    ack.call = 1;
    ack.kind = Kind::AckSent;
    ack.at = 380;
    ack.rx_burst = 3;
    ack.word_set = true;
    ack.word.group = 5;
    ack.word.frame_mask = 2;
    ack.word.rung = {6};
    ack.word.drive = wire::DriveAdvice::Down;
    log.receiver = {covered(Kind::Covered, 0, 13), closed, ack};
}

}  // namespace

ULTRA_TEST(aLostFinalAckLeavesReceiverBytesOnly) {
    auto log = oneTurn(Verdict::Missed);
    receive(log);
    std::ostringstream out;
    const auto totals = writeRecords(out, log, 5);
    CHECK(totals && totals->sent_rungs == "7=1");
    CHECK(totals && totals->covered == 5 && totals->acknowledged == 0);
    const auto csv = out.str();
    CHECK(csv.find("300,A,data_sent,7,0,,,2,6,3,100,,1,") != std::string::npos);
    CHECK(csv.find("300,A,member,,,,,2,6,3,,,,1,65536,1,0,13,") != std::string::npos);
    CHECK(csv.find("290,B,covered,,,0,5,1,6,3,") != std::string::npos);
    // When the descriptor is lost, only the read rung is known.
    CHECK(csv.find("310,B,settled,,,,,1,6,3,121,7,") != std::string::npos);
    CHECK(csv.find(",ack,5,2,6,down,0,,,,\n") != std::string::npos);
    CHECK(csv.find(",missed,") != std::string::npos);
}

ULTRA_TEST(ownRungMaskProgressIsCountedOnceThroughHoles) {
    auto log = oneTurn(Verdict::OwnRung);
    log.sender.back().word.rung = {7};
    receive(log);
    log.sender.push_back(covered(Kind::Acknowledged, 9, 2));
    log.sender.push_back(covered(Kind::Acknowledged, 0, 13));
    log.sender.push_back(covered(Kind::Acknowledged, 8, 5));
    std::ostringstream out;
    const auto totals = writeRecords(out, log, 5);
    CHECK(totals && totals->acknowledged == 5 && totals->covered == 5);
    const auto csv = out.str();
    CHECK(csv.find("acknowledged,,,1,3,") != std::string::npos);
    CHECK(csv.find("acknowledged,,,0,1,") != std::string::npos);
    CHECK(csv.find("acknowledged,,,3,5,") != std::string::npos);
    CHECK(csv.find("acknowledged,,,0,5,") == std::string::npos);
    std::ostringstream invalid;
    CHECK(!writeRecords(invalid, log, 4));
}

ULTRA_TEST(anUnsettledTurnHasNoInventedPeerOrVerdict) {
    auto log = oneTurn(Verdict::Pending);
    std::ostringstream out;
    CHECK(writeRecords(out, log, 5));
    CHECK(out.str().find("ack_disposition,,,,,2,6,,") != std::string::npos);
    CHECK(out.str().find(",pending,") != std::string::npos);
    log.sender.push_back(covered(Kind::Acknowledged, 0, 13));
    CHECK(!indexTrace(log));
    log.sender.pop_back();
    log.sender.push_back(log.sender.back());
    CHECK(!indexTrace(log));
    log.sender.resize(3);
    CHECK(!indexTrace(log));
}

ULTRA_TEST(anUnheardTurnCanRecutWithoutAReceiverOrARequestWord) {
    auto log = oneTurn(Verdict::Missed);
    Event move{};
    move.kind = Kind::Recut;
    move.call = 2;
    move.turn = 6;
    move.at = 400;
    move.epoch = 1;
    move.requested = {6};
    move.rung = {6};
    move.flag = true;
    log.sender.push_back(move);
    std::ostringstream out;
    CHECK(writeRecords(out, log, 5));
    CHECK(out.str().find("400,A,recut,6,1,,,2,6,,") != std::string::npos);
    CHECK(out.str().find(",6,1,,,,,,,,,,\n") != std::string::npos);
    log.sender.back().flag = false;
    log.sender.back().rung = {7};
    std::ostringstream refused;
    CHECK(writeRecords(refused, log, 5));
    CHECK(refused.str().find(",6,0,,,,,,,,,,\n") != std::string::npos);
}

ULTRA_TEST(traceIntegrityChecksApplyWithinEachStation) {
    auto log = oneTurn(Verdict::Applied);
    receive(log);
    log.receiver.push_back(log.receiver.back());
    CHECK(!indexTrace(log));
    log.receiver.pop_back();
    log.receiver[0].call = 2;
    CHECK(!indexTrace(log));
    log.receiver[0].call = 1;
    log.sender[2].slot = 0;
    CHECK(!indexTrace(log));
    log.sender[2].slot = 1;
    log.sender[1].turn = 5;
    CHECK(!indexTrace(log));
}

ULTRA_TEST(onlyTheStationsFileCorruptVerdictIdentifiesARefusedFile) {
    engine::StationEvent event{};
    event.kind = engine::StationEventKind::TransferFailed;
    event.transfer_end = engine::TransferEnd::LinkLost;
    CHECK(observe(event, 'B', 0).event == "transfer_failed");
    event.transfer_end = engine::TransferEnd::FileCorrupt;
    CHECK(observe(event, 'B', 0).event == "file_corrupt");
}

ULTRA_TEST(eachRereadIsReportedAndOnlySettledMembersCount) {
    auto log = oneTurn(Verdict::Missed);
    engine::StationEvent frame{};
    frame.kind = engine::StationEventKind::FrameHeard;
    frame.at = 310;
    frame.evidence.start = 201;
    frame.frame_kind = rx::RxEventKind::FrameDecoded;
    frame.evidence.reread_attempted = true;
    frame.evidence.reread_accepted = true;
    log.events.push_back(observe(frame, 'B', 80));
    frame.frame_kind = rx::RxEventKind::FrameFailed;
    frame.evidence.reread_accepted = false;
    log.events.push_back(observe(frame, 'B', 80));
    std::ostringstream out;
    const auto pending = writeRecords(out, log, 5);
    CHECK(pending && pending->reread == 0 && pending->rescued == 0);
    CHECK(out.str().find(",reread_attempted,reread_accepted,reread,rescued\n") !=
          std::string::npos);
    CHECK(out.str().find(",1,1,,\n") != std::string::npos);
    CHECK(out.str().find(",1,0,,\n") != std::string::npos);
    receive(log);
    auto& settled = log.receiver[1];
    settled.reread = 2;
    settled.rescued = 1;
    std::ostringstream closed;
    const auto totals = writeRecords(closed, log, 5);
    CHECK(totals && totals->reread == 2 && totals->rescued == 1);
    CHECK(closed.str().find(",,2,1\n") != std::string::npos);
    settled.rescued = 2;
    CHECK(!writeRecords(out, log, 5));
    settled.rescued = 0;
    CHECK(!writeRecords(out, log, 5));
    settled.reread = 0;
    settled.rescued = 1;
    CHECK(!writeRecords(out, log, 5));
}

ULTRA_TEST(onlyAnAttemptedDecodedMemberCanReportARereadAcceptance) {
    auto log = oneTurn(Verdict::Pending);
    log.events = {{100, 'B', "decoded", 40, false, true}};
    std::ostringstream out;
    CHECK(!writeRecords(out, log, 5));
    log.events = {{100, 'B', "failed", 40, true, true}};
    CHECK(!writeRecords(out, log, 5));
    log.events = {{100, 'B', "descriptor", 40, true, false}};
    CHECK(!writeRecords(out, log, 5));
}

ULTRA_TEST(theStationVerdictDoesNotInventAMissingRung) {
    engine::StationEvent event{};
    event.kind = engine::StationEventKind::AckHeard;
    event.frame_kind = rx::RxEventKind::FrameFailed;
    CHECK(observe(event, 'A', 0).event == "ack_late");
    event.evidence.start = 90;
    CHECK(observe(event, 'A', 0).event == "ack_missed");
    event.frame_kind = rx::RxEventKind::FrameDecoded;
    CHECK(observe(event, 'A', 0).event == "ack_rejected");
    event.ack_answered = true;
    CHECK(observe(event, 'A', 0).event == "ack_answered");
    event.kind = engine::StationEventKind::FrameHeard;
    event.frame_kind = rx::RxEventKind::DescriptorLost;
    CHECK(observe(event, 'B', 0).event == "descriptor_lost");
}

ULTRA_TEST(aDescriptorAndItsMembersKeepTheirAnchorAndDecisionSamples) {
    engine::StationEvent event{};
    event.kind = engine::StationEventKind::FrameHeard;
    event.frame_kind = rx::RxEventKind::DescriptorLost;
    event.at = 240;
    event.evidence.start = 121 + 80;
    auto log = oneTurn(Verdict::Missed);
    receive(log);
    log.events.push_back(observe(event, 'B', 80));
    event.frame_kind = rx::RxEventKind::FrameFailed;
    event.at = 310;
    log.events.push_back(observe(event, 'B', 80));
    event.kind = engine::StationEventKind::Connected;
    CHECK(!observe(event, 'B', 80).chirp_at);
    std::ostringstream out;
    CHECK(writeRecords(out, log, 5));
    const auto text = out.str();
    CHECK(text.find("240,B,descriptor_lost,,,,,,,,121,") != std::string::npos);
    CHECK(text.find("310,B,failed,,,,,,,,121,") != std::string::npos);
    CHECK(text.find("310,B,settled,,,,,1,6,3,121,") != std::string::npos);
}

}  // namespace ultra::sweep

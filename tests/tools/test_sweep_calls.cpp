// transfer_sweep's whole calls between two live stations: ULTRA_ISOLATED_TEST, run by CTest's
// transfer_sweep_swapped_call (tools/CMakeLists.txt), skipped on plain Debug (live_call.hpp).

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include "check.hpp"
#include "link/callsign_item.hpp"
#include "link/file_stream.hpp"
#include "sweep_common/options.hpp"
#include "tools/live_call.hpp"
#include "transfer_sweep/calls.hpp"
#include "transfer_sweep/cells.hpp"
#include "transfer_sweep/run.hpp"
#include "transfer_sweep/trace.hpp"

namespace ultra::sweep {

namespace {

// Four hourly observations, one 64-byte line each. Keep the labels and vary the readings.
std::vector<std::uint8_t> bulletin(std::size_t, std::uint64_t, std::size_t) {
    constexpr std::string_view kMessage =
        "VE2ABC WX 1200Z SITE ALPHA WIND 270/12 TEMP +13 PRESS 1013 HPA\r\n"
        "VE2ABC WX 1300Z SITE ALPHA WIND 280/10 TEMP +14 PRESS 1014 HPA\r\n"
        "VE2ABC WX 1400Z SITE ALPHA WIND 280/11 TEMP +15 PRESS 1014 HPA\r\n"
        "VE2ABC WX 1500Z SITE ALPHA WIND 290/08 TEMP +15 PRESS 1015 HPA\r\n";
    static_assert(kMessage.size() == 256);
    return {kMessage.begin(), kMessage.end()};
}

void checkShortDelivery(FileSource& source, bool compressed) {
    TransferCell cell;
    cell.file_bytes = 256;
    cell.first_rung = kNoRung;
    cell.paths[0].snr_db = cell.paths[1].snr_db = 20;
    cell.short_attempts = {1, 1};
    cell.timeout_s = 130;
    const auto limits = ceilingsOf(cell);
    CHECK(limits.has_value());
    if (!limits) return;
    std::ostringstream timeline;
    RunAudit audit{*limits, &timeline};
    const auto run = runTransfer(cell, 1001, nullptr, &audit, source);
    CHECK(run.delivered && run.file_matches && run.calls.size() == 1);
    if (!run.delivered || run.calls.size() != 1) return;
    const auto& call = run.calls.front();
    CHECK(call.short_done && !call.fallback && call.same_setup && call.delivered_once);
    CHECK(call.caller_identified && !call.transfer_ident);
    CHECK(timeline.str().find("callsign=0..18") != std::string::npos);
    CHECK(audit.result.exitCode() == 0 && audit.result.totals.acks > 0);
    CHECK(audit.result.totals.capacity_bytes >= audit.stream.bytes());
    CHECK((audit.stream.header_bytes > link::kFileHeaderBytes) == compressed);
    CHECK(audit.stream.bytes() == audit.stream.item_bytes + link::kCallsignItemBytes);
    CHECK((audit.stream.item_bytes < cell.file_bytes + link::kFileHeaderBytes) == compressed);
    FileCoverage received(audit.stream);
    for (const auto& row : run.receiver_trace)
        if (row.kind == engine::TraceKind::Covered)
            CHECK(received.acknowledge(row.offset, row.length).has_value());
    CHECK(received.holds(0, audit.stream.bytes()));
    CHECK(received.covered() == audit.stream.item_bytes - audit.stream.header_bytes);
    CHECK(goodputBps(run, cell.file_bytes) == 8.0 * 256 / (run.sent_s - run.connected_s));
}

// The answerer's pick reaches the caller before its first DATA. Compare the logged key-down to
// both runs, including the one that kept no station log.
void checkAutomaticStart(const TransferResult& result, const TransferResult& plain,
                         std::span<const Record> log) {
    const auto sent = std::ranges::find(log, Observation::DataSent, &Record::kind);
    CHECK(sent != log.end());
    if (sent == log.end()) return;
    CHECK(sent->station == 'B' && isOfdm(sent->rung));
    for (const TransferResult* call : {&result, &plain}) {
        CHECK(call->calls.size() == 1 && call->calls.front().same_setup);
        CHECK(call->start.picked_rung == sent->rung);
        CHECK(call->start.first_sent_rung == sent->rung);
    }
}

// The same call with and without the trace. FrameSent counts key-downs, the cards time them.
void checkAirtime(const TransferResult& result, const TransferResult& plain) {
    CHECK(plain.delivered && result.elapsed_s == plain.elapsed_s);
    CHECK(result.sender_keydowns == plain.sender_keydowns);
    CHECK(result.receiver_keydowns == plain.receiver_keydowns);
    CHECK(result.calls.size() == 1 && plain.calls.size() == 1);
    if (result.calls.size() != 1 || plain.calls.size() != 1) return;
    const auto& call = result.calls.front();
    CHECK(call.airtime_caller_s > 0.0 && call.airtime_callee_s > 0.0);
    CHECK(call.airtime_caller_s == plain.calls.front().airtime_caller_s);
    CHECK(call.airtime_callee_s == plain.calls.front().airtime_callee_s);
}

void checkClimb(std::span<const Record> log, std::string_view path) {
    // On this clean path every burst's descriptor reaches A, including the change B made.
    std::vector<RungCode> sent;
    std::vector<RungCode> heard;
    for (const Record& record : log) {
        if (record.kind == Observation::DataSent) {
            CHECK(record.station == 'B');
            sent.push_back(record.rung);
        } else if (record.kind == Observation::Descriptor) {
            CHECK(record.station == 'A');
            heard.push_back(record.rung);
        } else {
            CHECK(record.rung == kNoRung);
        }
    }
    CHECK(!sent.empty() && sent.front() == RungCode{4} && sent.back() == RungCode{5});
    CHECK(heard == sent);
    if (sent.empty()) return;
    CHECK(path == "4x1 command 5x" + std::to_string(sent.size() - 1));
}

}  // namespace

// A card serves complete callbacks even at the last air sample. Replay one clean call
// up to a verdict and up to the preceding sample. Only the former earns that verdict.
ULTRA_ISOLATED_TEST(onlyVerdictsThroughTheLastAirSampleCount) {
    if (skipLiveCall()) return;
    TransferCell cell;
    cell.file_bytes = 256;
    cell.first_rung = kNoRung;
    cell.paths[0].snr_db = cell.paths[1].snr_db = 20;
    cell.radios.clock_ppm = 0.0;
    cell.short_attempts = {1, 1};
    cell.timeout_s = 130;
    const auto whole = runTransfer(cell, 1001);
    CHECK(whole.delivered && whole.received_s < whole.sent_s);
    if (!whole.delivered || whole.received_s >= whole.sent_s) return;
    const auto through = [&cell](SampleTime limit) {
        cell.timeout_s = airSeconds(limit, 0.0);
        return runTransfer(cell, 1001);
    };
    const SampleTime receipt = samplesOf(whole.received_s);
    const SampleTime confirmation = samplesOf(whole.sent_s);
    const auto early = through(receipt - 1);
    CHECK(!early.receiver_received && !early.file_matches && early.received_s == 0.0);
    CHECK(early.calls.size() == 1 && !early.calls.front().delivered_once);
    CHECK(early.elapsed_s == airSeconds(receipt - 1, 0.0));
    const auto pending = through(confirmation - 1);
    CHECK(pending.receiver_received && pending.file_matches);
    CHECK(!pending.sender_sent && pending.sent_s == 0.0 && !pending.delivered);
    CHECK(pending.elapsed_s == airSeconds(confirmation - 1, 0.0));
    CHECK(goodputBps(pending, cell.file_bytes) == 0.0);
    const auto exact = through(confirmation);
    CHECK(exact.delivered && exact.elapsed_s == whole.sent_s);
}

ULTRA_ISOLATED_TEST(aShortCallAuditsTheWeatherBulletinAndItsRawControl) {
    if (skipLiveCall()) return;
    checkShortDelivery(bulletin, true);
    checkShortDelivery(callFile, false);
}

ULTRA_ISOLATED_TEST(aScriptedClimbReachesTheReceiverWhenBSends) {
    if (skipLiveCall()) return;
    Plan plan;
    // Four KiB spans the first window and needs fewer turns if the climb takes effect.
    plan.cell.file_bytes = 4096;
    plan.cell.timeout_s = 300.0;
    const Options options{{"arm", "hold"}, {"rung", "4"},    {"out", "unused"},
                          {"wish", "1:5"}, {"snr-db", "25"}, {"direction", "ba"}};
    CHECK(!configureCalls(plan, options));
    CHECK(!configureCells(plan, options));
    CHECK(plan.cells.size() == 1);
    if (plan.cells.size() != 1) return;
    const auto& scripted = plan.cells.front();
    CHECK(!scripted.ofdm_rate && !scripted.receiver_commands && scripted.wishes.size() == 1);
    Plan commands;
    CHECK(!configureCalls(commands, {{"arm", "commands"}, {"rung", "4"}, {"out", "unused"}}));
    CHECK(commands.cell.ofdm_rate && commands.cell.receiver_commands);
    TransferCell hold = scripted;
    hold.wishes.clear();
    const auto limits = ceilingsOf(hold);
    CHECK(limits.has_value());
    if (!limits) return;
    RunAudit fixed{*limits, nullptr};
    RunAudit climb{*limits, nullptr};
    const auto a = runTransfer(hold, 1001, nullptr, &fixed);
    std::vector<Record> log;
    const auto b = runTransfer(scripted, 1001, &log, &climb);
    CHECK(a.delivered && b.delivered);
    CHECK(a.start.picked_rung == kNoRung && a.start.first_sent_rung == RungCode{4});
    CHECK(b.start.picked_rung == kNoRung && b.start.first_sent_rung == RungCode{4});
    CHECK(a.connected_s == b.connected_s);
    CHECK(b.sender_ack_windows < a.sender_ack_windows);
    CHECK(fixed.sent_path == "4x" + std::to_string(a.sender_ack_windows));
    checkClimb(log, climb.sent_path);
}

// The same caller reaches a peer that answers short calls and one that waits for a full
// Connect. Both handshakes name the first DATA rung. A fallback is still one delivery.
ULTRA_ISOLATED_TEST(aWholeCallTracksTheShortHandshakeAndItsFallback) {
    if (skipLiveCall()) return;
    for (const int answers : {1, 0}) {
        Plan plan;
        plan.cell.short_attempts = {1, answers};
        plan.cell.file_bytes = 73;
        plan.cell.timeout_s = 130.0;
        const Options options{{"arm", "commands"},
                              {"rung", "auto"},
                              {"snr-db", "20"},
                              {"direction", "ba"},
                              {"out", "unused"}};
        CHECK(!configureCalls(plan, options));
        CHECK(!configureCells(plan, options));
        CHECK(plan.cells.size() == 1);
        if (plan.cells.size() != 1) continue;
        const auto cell = onSeed(plan.cells.front(), 1001);
        const auto limits = ceilingsOf(cell);
        CHECK(limits.has_value());
        if (!limits) continue;
        RunAudit audit{*limits, nullptr};
        const TransferResult run = runTransfer(cell, 1001, nullptr, &audit);
        CHECK(run.delivered && run.calls.size() == 1);
        if (run.calls.size() != 1) continue;
        const auto& call = run.calls.front();
        CHECK(call.short_done == (answers == 1));
        CHECK(call.fallback == (answers == 0));
        CHECK(audit.result.exitCode() == 0);
        CHECK(audit.stream.bytes() == audit.stream.item_bytes + (answers ? 18 : 0));
        CHECK(call.same_setup && call.delivered_once);
        CHECK(isOfdm(run.start.picked_rung));
        CHECK(run.start.picked_rung == run.start.first_sent_rung);
    }
}

// The hold arm reaches the receiver's station (Codex on #348): on a clean 25 dB call from rung 3,
// the first ACK commands rung 4 in the commands arm and nothing in hold. The scripted climb above
// cannot tell: its script acts with the receiver's commands off or on.
ULTRA_ISOLATED_TEST(theHoldArmsFirstAckCommandsNothing) {
    if (skipLiveCall()) return;
    for (const std::string_view arm : {std::string_view{"hold"}, std::string_view{"commands"}}) {
        Plan plan;
        plan.cell.file_bytes = 150;
        plan.cell.timeout_s = 120.0;
        const Options options{{"arm", std::string(arm)},
                              {"rung", "3"},
                              {"snr-db", "25"},
                              {"direction", "ba"},
                              {"out", "unused"}};
        CHECK(!configureCalls(plan, options));
        CHECK(!configureCells(plan, options));
        CHECK(plan.cells.size() == 1);
        if (plan.cells.size() != 1) continue;
        CHECK(!callCellsRefusal(plan.cells));
        const auto cell = onSeed(plan.cells.front(), 1001);
        const auto limits = ceilingsOf(cell);
        CHECK(limits.has_value());
        if (!limits) continue;
        RunAudit audit{*limits, nullptr};
        const TransferResult run = runTransfer(cell, 1001, nullptr, &audit);
        CHECK(run.delivered);
        // The command on the final answer has no following transmission.
        CHECK(audit.sent_path == "3x1");
        CHECK(run.start.picked_rung == kNoRung && run.start.first_sent_rung == RungCode{3});
        const auto ack = std::ranges::find_if(run.receiver_trace, [](const engine::CallTrace& r) {
            return r.kind == engine::TraceKind::AckSent;
        });
        CHECK(ack != run.receiver_trace.end());
        if (ack == run.receiver_trace.end()) continue;
        CHECK(ack->word_set);
        CHECK(ack->word.rung == (arm == "hold" ? kNoRung : RungCode{4}));
    }
}

// --direction ba: B calls A and sends the file. Each card is half the offset off, B fast, so the
// sender's verdict reads on B's clock.
ULTRA_ISOLATED_TEST(theFileGoesFromBToAWhenBSends) {
    if (skipLiveCall()) return;
    TransferCell base;
    base.radios.clock_ppm = 100.0;
    base.file_bytes = 150;
    base.timeout_s = 120.0;  // three times the ~37 s such a call takes from A (16.7 s to connect)
    base.first_rung = kNoRung;  // let A pick on the Connect sent by B
    Plan plan;
    plan.cell = base;
    CHECK(!configureCells(plan, {{"snr-db", "15"}, {"direction", "ba"}}));
    const auto& cells = plan.cells;
    CHECK(cells.size() == 1 && cells.front().sender == 1);
    if (cells.size() != 1) return;
    std::vector<Record> log;
    const TransferResult result = runTransfer(cells.front(), 1001, &log);
    CHECK(result.delivered);
    const auto plain = runTransfer(cells.front(), 1001);
    checkAutomaticStart(result, plain, log);
    checkAirtime(result, plain);
    // Each event's stations, by its kind: B called and sent, A took the file.
    const auto stations = [&log](Observation kind) {
        std::vector<char> found;
        for (const Record& record : log)
            if (record.kind == kind) found.push_back(record.station);
        return found;
    };
    const auto callers = stations(Observation::Calling);  // a CONNECT and any retries
    CHECK(!callers.empty() && std::ranges::count(callers, 'B') == std::ssize(callers));
    CHECK(stations(Observation::FileSent) == std::vector<char>{'B'});
    CHECK(stations(Observation::FileReceived) == std::vector<char>{'A'});
    const auto sent = std::ranges::find(log, Observation::FileSent, &Record::kind);
    if (sent != log.end()) {
        CHECK(result.sent_s == airSeconds(sent->at, 50.0));
    }
    // The result names the roles: its sender's counts are B's records, its receiver's A's. Only
    // the sender hears ACK windows, so read by station its count would be A's, none.
    const auto count = [&stations](char station, std::initializer_list<Observation> kinds) {
        std::ptrdiff_t found = 0;
        for (const Observation kind : kinds)
            found += std::ranges::count(stations(kind), station);
        return found;
    };
    CHECK(result.sender_keydowns == count('B', {Observation::Sent, Observation::DataSent}));
    CHECK(result.receiver_keydowns == count('A', {Observation::Sent, Observation::DataSent}));
    CHECK(stations(Observation::DataSent) == std::vector<char>{'B'});
    CHECK(result.sender_ack_windows > 0 &&
          result.sender_ack_windows == count('B', {Observation::Answered, Observation::Rejected,
                                                   Observation::Missed, Observation::Late}));
    CHECK(result.sender_ack_answered == count('B', {Observation::Answered}));
}

}  // namespace ultra::sweep

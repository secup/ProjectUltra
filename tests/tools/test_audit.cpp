#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "tools/raw_stream.hpp"
#include "transfer_sweep/audit.hpp"

namespace ultra::sweep {

namespace {

using engine::CallTrace;
using engine::TraceKey;
using engine::TraceKind;

CallTrace report(TraceKey key, SampleTime begin, SampleTime end) {
    CallTrace row{};
    row.kind = TraceKind::KeyedSpan;
    row.key = key;
    row.scheduled = begin;
    row.begin = begin;
    row.at = end;
    return row;
}

struct Trial {
    sim::StationAirSpans a;
    sim::StationAirSpans b;
    std::vector<CallTrace> tx;
    std::vector<CallTrace> rx;
    Ceilings limits{2000.0, 10000.0, 1000.0};

    AuditCall call() const { return {{tx}, {rx}, rawStream(8), 10.0}; }

    AuditResult run(bool delivered = false) const {
        const auto records = call();
        return auditResult(records, auditEvidence(records, {{a, 0}, {b, 0}, 0}, limits, delivered));
    }

    void send() {
        constexpr RungCode kRung{3};
        const auto end = engine::dataBurstSamples(Band::Wide, kRung, 1);
        tx.push_back(report(TraceKey::Data, 0, end));
        CallTrace burst{};
        burst.kind = TraceKind::DataKeyDown;
        burst.chirp_at = 0;
        burst.at = end;
        burst.rung = kRung;
        burst.count = 1;
        burst.epoch = 0;
        tx.push_back(burst);
        CallTrace frame{};
        frame.kind = TraceKind::Member;
        frame.at = end;
        frame.length = 16;
        tx.push_back(frame);
        a.keyed = {{0, end}};
        a.on_air = a.keyed;
    }
};

std::string verdict(const AuditResult& result) {
    std::ostringstream out;
    writeVerdict(out, result, 7, 12345, 2);
    return out.str();
}

void rejects(const AuditResult& result, int code, const std::string& text) {
    CHECK(result.exitCode() == code);
    CHECK(result.totals.calls == 1 && result.totals.invalid == 1);
    const auto line = verdict(result);
    CHECK(line.starts_with("audit row=7 seed=12345 call=2 fail exit=" + std::to_string(code)));
    CHECK(line.find(text) != std::string::npos);
    CHECK(std::ranges::count(line, '\n') == 1);
}

}  // namespace

ULTRA_TEST(aCleanTimeoutDoesNotFailTheAirAudit) {
    const Trial trial;
    const auto result = trial.run();
    CHECK(result.exitCode() == 0 && result.totals.invalid == 0);
    CHECK(verdict(result) == "audit row=7 seed=12345 call=2 pass elapsed_s=10\n");
    CHECK(result.totals.samples[static_cast<std::size_t>(AirUse::Listen)] == 480000);
    CHECK(std::ranges::all_of(result.totals.failures, [](auto count) { return count == 0; }));
}

ULTRA_TEST(aFalseAckReportsTheKeyTimeOrTheUnmatchedUse) {
    Trial trial;
    trial.send();
    trial.rx.push_back(report(TraceKey::Ack, 384000, 384200));
    CallTrace ack{};
    ack.at = 384200;
    ack.kind = TraceKind::AckSent;
    ack.word_set = true;
    ack.word.group = 1;
    trial.rx.push_back(ack);
    rejects(trial.run(), 5, "false_ack_s=8");
    trial.rx.clear();
    ack.kind = TraceKind::AckDisposition;
    ack.at = 432000;
    ack.disposition = engine::TraceDisposition::Applied;
    trial.tx.push_back(ack);
    rejects(trial.run(), 5, "false_ack_s=9");
}

ULTRA_TEST(impossibleBytesAndImpossibleRatesHaveDifferentExits) {
    Trial trial;
    rejects(trial.run(true), 6, "capacity_s=10");
    trial.limits.shannon_bps = 6.0;
    const auto both = trial.run(true);
    rejects(both, 6, "shannon_s=10");
    CHECK(std::accumulate(both.totals.failures.begin(), both.totals.failures.end(),
                          std::size_t{0}) == 2);
    trial.send();
    rejects(trial.run(true), 7, "shannon_s=10");
}

ULTRA_TEST(theEarliestFaultSetsTheExitAndTheOthersStayVisible) {
    Trial trial;
    auto late = report(TraceKey::Control, 96000, 100000);
    late.scheduled = 0;
    trial.tx.push_back(late);
    rejects(trial.run(), 9, "late_key_s=2");
    trial.a.keyed = {{0, 100000}};
    trial.b.keyed = {{48000, 48001}};
    const auto both = trial.run();
    rejects(both, 8, "both_keyed_s=1");
    CHECK(verdict(both).find("late_key_s=2") != std::string::npos);
    CHECK(both.totals.samples[static_cast<std::size_t>(AirUse::BothKeyed)] == 1);
}

ULTRA_TEST(aMissingTimelineSampleInvalidatesTheRun) {
    const Trial trial;
    const auto call = trial.call();
    auto evidence = auditEvidence(call, {{trial.a, 0}, {trial.b, 0}, 0}, trial.limits, false);
    evidence.air.rows.front().span.end -= 1;
    evidence.air.check = checkTimeline(evidence.air.rows, 480000);
    rejects(auditResult(call, evidence), 10, "tiling_s=");
}

ULTRA_TEST(deafExposureIsReportedForBothDirectionsWithoutChargingItTwice) {
    Trial trial;
    trial.send();
    trial.b.deaf = {{110000, 111000}, {250000, 250003}};
    trial.a.deaf = {{300000, 300004}};
    trial.tx.push_back(report(TraceKey::Control, 250000, 250010));
    trial.rx.push_back(report(TraceKey::Ack, 300000, 300010));
    trial.a.keyed.push_back({250000, 250010});
    trial.a.on_air = trial.a.keyed;
    trial.b.keyed = {{300000, 300010}};
    trial.b.on_air = trial.b.keyed;
    const auto result = trial.run();
    CHECK(result.exitCode() == 0);
    const auto& totals = result.totals;
    CHECK(totals.data_deaf == 1000 && totals.ack_deaf == 4 && totals.control_deaf == 3);
    CHECK(totals.samples[static_cast<std::size_t>(AirUse::Deaf)] == 1000);
    CHECK(std::accumulate(totals.samples.begin(), totals.samples.end(), SampleTime{0}) == 480000);
}

ULTRA_TEST(aWrongRungCountsOncePerSettledBurstWithoutFailingTheAudit) {
    Trial trial;
    trial.send();
    CallTrace settled{};
    settled.kind = TraceKind::Settled;
    settled.chirp_at = 0;
    settled.at = trial.tx.back().at;
    settled.read_rung = RungCode{4};
    settled.failed = 13;
    trial.rx.push_back(settled);
    const auto result = trial.run();
    CHECK(result.exitCode() == 0);
    CHECK(result.totals.wrong_rung_bursts == 1);
    AuditTotals cell;
    cell.add(result.totals);
    cell.add(result.totals);
    CHECK(cell.wrong_rung_bursts == 2);
}

ULTRA_TEST(auditColumnsPoolCallsAndKeepEachFailureCount) {
    Trial trial;
    AuditTotals cell;
    cell.add(trial.run().totals);
    trial.tx.push_back(report(TraceKey::Control, 0, 48000));
    trial.a.keyed = {{0, 48000}};
    trial.a.on_air = trial.a.keyed;
    trial.b.deaf = {{24000, 48000}};
    cell.add(trial.run(true).totals);
    CHECK(cell.calls == 2 && cell.invalid == 1);
    std::ostringstream columns;
    std::ostringstream totals;
    writeAuditColumns(columns);
    writeAuditTotals(totals, cell);
    std::istringstream names(columns.str());
    std::istringstream values(totals.str());
    std::string name;
    std::string value;
    std::size_t checked = 0;
    while (std::getline(names, name, ',')) {
        CHECK(static_cast<bool>(std::getline(values, value, ',')));
        if (name == "audit_calls" && value == "2") ++checked;
        if (name == "audit_wrong_rung_bursts" && value == "0") ++checked;
        if (name == "audit_capacity_failures" && value == "1") ++checked;
        if (name == "audit_control_deaf_s" && value == "0.5") ++checked;
        if (name == "audit_control_samples" && value == "48000") ++checked;
        if (name == "audit_listen_samples" && value == "480000") ++checked;
        if (name == "audit_close_samples" && value == "432000") ++checked;
    }
    CHECK(checked == 7);
    CHECK(!std::getline(values, value, ','));
}

ULTRA_TEST(anOverflowCannotBecomeAPassingAirtimeTotal) {
    AuditTotals pooled;
    pooled.samples[0] = std::numeric_limits<SampleTime>::max();
    AuditTotals call;
    call.samples[0] = 1;
    bool caught = false;
    try {
        pooled.add(call);
    } catch (const std::overflow_error&) {
        caught = true;
    }
    CHECK(caught);
}

}  // namespace ultra::sweep

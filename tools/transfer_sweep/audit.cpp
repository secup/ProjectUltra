#include "transfer_sweep/audit.hpp"

#include <algorithm>
#include <iomanip>
#include <limits>
#include <ostream>
#include <sstream>
#include <stdexcept>

#include "transfer_sweep/study.hpp"

namespace ultra::sweep {

namespace {

constexpr std::array kCategories{"listen",    "keying",     "data_head",  "duplicate", "useful",
                                 "redundant", "refused",    "deaf",       "lost",      "ack",
                                 "control",   "both_keyed", "turnaround", "dead",      "close",
                                 "late",      "open"};
static_assert(kCategories.size() == static_cast<std::size_t>(AirUse::Count));

struct Check {
    std::string_view name;
    int code;
};

constexpr std::array kChecks{Check{"false_ack", 5},  Check{"capacity", 6}, Check{"shannon", 7},
                             Check{"both_keyed", 8}, Check{"late_key", 9}, Check{"tiling", 10}};
static_assert(kChecks.size() == kAuditChecks);

// The same field lists define the pooled sums and their CSV columns.
struct Counter {
    std::string_view name;
    std::size_t AuditTotals::* field;
};

constexpr std::array kCounters{Counter{"calls", &AuditTotals::calls},
                               Counter{"invalid", &AuditTotals::invalid},
                               Counter{"capacity_bytes", &AuditTotals::capacity_bytes},
                               Counter{"members", &AuditTotals::members},
                               Counter{"duplicates", &AuditTotals::duplicates},
                               Counter{"survived", &AuditTotals::survived},
                               Counter{"refusals", &AuditTotals::refusals},
                               Counter{"unpaired_reads", &AuditTotals::unpaired_reads},
                               Counter{"unpaired_acceptances", &AuditTotals::unpaired_acceptances},
                               Counter{"wrong_rung_bursts", &AuditTotals::wrong_rung_bursts},
                               Counter{"acks", &AuditTotals::acks}};

struct Duration {
    std::string_view name;
    SampleTime AuditTotals::* field;
};

constexpr std::array kDurations{Duration{"data_deaf", &AuditTotals::data_deaf},
                                Duration{"ack_deaf", &AuditTotals::ack_deaf},
                                Duration{"control_deaf", &AuditTotals::control_deaf},
                                Duration{"clipped", &AuditTotals::clipped}};

template <typename T>
void increase(T& total, T value) {
    if (value > std::numeric_limits<T>::max() - total)
        throw std::overflow_error("audit total overflow");
    total += value;
}

// These overlaps describe activity already in the timeline. A decoded DATA member
// can include a deaf interval without losing any useful airtime.
void countOverlap(AuditTotals& totals, const AuditCall& call, const AirSlice& row) {
    const auto& charge = row.charge;
    if (!charge.key || charge.use == AirUse::Late) return;
    const bool tx = charge.side == AirSide::Sender;
    const auto& peer = tx ? row.receiver : row.sender;
    if (!peer.gate.receiver_deaf) return;
    const auto& trace = tx ? call.sender : call.receiver;
    const auto samples = row.span.end - row.span.begin;
    switch (trace.records[*charge.key].key) {
        case engine::TraceKey::Control:
            totals.control_deaf += samples;
            break;
        case engine::TraceKey::Ack:
            totals.ack_deaf += samples;
            break;
        case engine::TraceKey::Data:
            totals.data_deaf += samples;
            break;
        case engine::TraceKey::None:
            throw std::invalid_argument("missing key kind");
    }
}

std::optional<double> timeOf(std::optional<SampleTime> at) {
    if (!at) return std::nullopt;
    return secondsFromSamples(*at);
}

void check(AuditResult& result, AuditCheck kind, std::optional<double> at) {
    if (!at) return;
    const auto i = static_cast<std::size_t>(kind);
    result.failed_at_s[i] = at;
    result.totals.failures[i] = 1;
    result.totals.invalid = 1;
}

}  // namespace

DataSetup auditedSetup(const StudyCall& setup, bool connected, bool received) {
    if (!connected) {
        if (setup.short_done || (received && !setup.first_burst))
            throw std::runtime_error("file without setup");
        return setup.first_burst ? DataSetup::Short : DataSetup::Failed;
    }
    if (!setup.same_setup) throw std::runtime_error("inconsistent DATA setup");
    if (!setup.short_done) return setup.first_burst ? DataSetup::Short : DataSetup::Full;
    if (setup.fallback || setup.transfer_ident || (received && !setup.caller_identified))
        throw std::runtime_error("invalid short file setup or caller identification");
    return DataSetup::Short;
}

AuditEvidence auditEvidence(const AuditCall& call, const AuditRadios& radios,
                            const Ceilings& limits, bool delivered) {
    AuditEvidence evidence;
    evidence.data = sentData(call, delivered, limits);
    evidence.acks = checkAcks(call, evidence.data);
    evidence.outcomes = memberOutcomes(call, evidence.data, radios.delay);
    evidence.air = airCost(call, evidence.outcomes, radios.sender, radios.receiver);
    return evidence;
}

AuditResult auditResult(const AuditCall& call, const AuditEvidence& evidence) {
    AuditResult result;
    result.elapsed_s = call.elapsed_s;
    const auto& air = evidence.air;
    auto& totals = result.totals;
    totals.calls = 1;
    totals.samples = air.samples;
    totals.survived = air.survived;
    totals.clipped = air.clipped;
    totals.refusals = evidence.outcomes.refusals;
    totals.unpaired_reads = evidence.outcomes.unpaired_reads;
    totals.unpaired_acceptances = evidence.outcomes.unpaired_acceptances;
    totals.wrong_rung_bursts = evidence.outcomes.wrong_rung_bursts;
    totals.capacity_bytes = evidence.data.capacity_bytes;
    totals.members = evidence.data.members.size();
    totals.duplicates = static_cast<std::size_t>(
        std::ranges::count(evidence.data.members, true, &SentMember::duplicate));
    totals.acks = evidence.acks.claims.size();
    for (const auto& row : air.rows)
        countOverlap(totals, call, row);

    check(result, AuditCheck::FalseAck, evidence.acks.false_ack_s);
    if (evidence.data.over_capacity) check(result, AuditCheck::Capacity, call.elapsed_s);
    if (evidence.data.over_shannon) check(result, AuditCheck::Shannon, call.elapsed_s);
    check(result, AuditCheck::BothKeyed, timeOf(air.check.both_keyed));
    check(result, AuditCheck::Late, timeOf(air.late));
    check(result, AuditCheck::Tiling, timeOf(air.check.broken));
    return result;
}

void AuditTotals::add(const AuditTotals& call) {
    for (std::size_t i = 0; i < samples.size(); ++i)
        increase(samples[i], call.samples[i]);
    for (std::size_t i = 0; i < failures.size(); ++i)
        increase(failures[i], call.failures[i]);
    for (const auto& item : kCounters)
        increase(this->*item.field, call.*item.field);
    for (const auto& item : kDurations)
        increase(this->*item.field, call.*item.field);
}

int AuditResult::exitCode() const {
    std::optional<double> first;
    int code = 0;
    for (std::size_t i = 0; i < kChecks.size(); ++i) {
        const auto at = failed_at_s[i];
        if (at && (!first || *at < *first)) {
            first = at;
            code = kChecks[i].code;
        }
    }
    return code;
}

std::string_view airUseName(AirUse use) {
    return kCategories.at(static_cast<std::size_t>(use));
}

void writeVerdict(std::ostream& out, const AuditResult& result, std::size_t row, std::uint64_t seed,
                  std::size_t call) {
    std::ostringstream line;
    line << std::setprecision(17) << "audit row=" << row << " seed=" << seed << " call=" << call;
    if (result.exitCode() == 0) {
        line << " pass elapsed_s=" << result.elapsed_s;
    } else {
        line << " fail exit=" << result.exitCode();
        for (std::size_t i = 0; i < kChecks.size(); ++i)
            if (const std::optional<double> at = result.failed_at_s[i])
                line << ' ' << kChecks[i].name << "_s=" << *at;
    }
    out << line.str() << '\n';
}

void writeAuditColumns(std::ostream& out) {
    for (const auto& item : kCounters)
        out << ",audit_" << item.name;
    for (const auto& item : kChecks)
        out << ",audit_" << item.name << "_failures";
    for (const auto* name : kCategories)
        out << ",audit_" << name << "_samples";
    for (const auto& item : kDurations)
        out << ",audit_" << item.name << "_s";
}

void writeAuditTotals(std::ostream& out, const AuditTotals& totals) {
    for (const auto& item : kCounters)
        out << ',' << totals.*item.field;
    for (const auto count : totals.failures)
        out << ',' << count;
    for (const auto samples : totals.samples)
        out << ',' << samples;
    for (const auto& item : kDurations)
        out << ',' << secondsFromSamples(totals.*item.field);
}

}  // namespace ultra::sweep

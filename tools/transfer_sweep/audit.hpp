#pragma once

// Keep the full evidence for one call only. Each parallel job returns a fixed-size
// verdict. The caller reports them in plan order, independent of worker completion.
#include <array>
#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <optional>
#include <string_view>

#include "transfer_sweep/ack_claims.hpp"
#include "transfer_sweep/air_cost.hpp"

namespace ultra::sweep {

struct StudyCall;

// A caller can miss the short answer and connect again via the full exchange.
DataSetup auditedSetup(const StudyCall& setup, bool connected, bool received);

struct AuditRadios {
    RadioLog sender;
    RadioLog receiver;
    SampleTime delay;  // radioDelay, for pairing only
};

struct AuditEvidence {
    SentData data;
    AckChecks acks;
    MemberOutcomes outcomes;
    AirCost air;
};

AuditEvidence auditEvidence(const AuditCall& call, const AuditRadios& radios,
                            const Ceilings& limits, bool delivered);

enum class AuditCheck : std::uint8_t {
    FalseAck,
    Capacity,
    Shannon,
    BothKeyed,
    Late,
    Tiling,
    Count
};
inline constexpr auto kAuditChecks = static_cast<std::size_t>(AuditCheck::Count);

struct AuditTotals {
    std::array<SampleTime, static_cast<std::size_t>(AirUse::Count)> samples{};
    std::array<std::size_t, kAuditChecks> failures{};  // calls failing each check
    SampleTime data_deaf = 0;
    SampleTime ack_deaf = 0;
    SampleTime control_deaf = 0;
    SampleTime clipped = 0;
    std::size_t survived = 0;
    std::size_t refusals = 0;
    std::size_t unpaired_reads = 0;
    std::size_t unpaired_acceptances = 0;
    std::size_t wrong_rung_bursts = 0;
    std::size_t capacity_bytes = 0;
    std::size_t members = 0;
    std::size_t duplicates = 0;
    std::size_t acks = 0;
    std::size_t calls = 0;
    std::size_t invalid = 0;

    void add(const AuditTotals& call);
};

struct AuditResult {
    AuditTotals totals;
    std::array<std::optional<double>, kAuditChecks> failed_at_s{};
    double elapsed_s = 0.0;

    int exitCode() const;  // first failure on the air, check order breaks ties
};

AuditResult auditResult(const AuditCall& call, const AuditEvidence& evidence);
std::string_view airUseName(AirUse use);
void writeVerdict(std::ostream& out, const AuditResult& result, std::size_t row, std::uint64_t seed,
                  std::size_t call);
void writeAuditColumns(std::ostream& out);
void writeAuditTotals(std::ostream& out, const AuditTotals& totals);

}  // namespace ultra::sweep

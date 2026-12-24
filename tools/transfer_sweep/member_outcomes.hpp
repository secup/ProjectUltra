#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "sim/air.hpp"
#include "transfer_sweep/sent_data.hpp"

namespace ultra::sweep {

// The first air sample whose card position reaches this edge (VirtualCard::stamp).
SampleTime airEdge(SampleTime at, double clock_ppm);

// Air samples between the two radios' traces, excluding the cards' own buffers.
SampleTime radioDelay(const sim::Air& air, std::size_t sender, std::size_t receiver);

enum class MemberUse : std::uint8_t { Duplicate, Useful, Redundant, Refused, Deaf, Lost };

struct MemberOutcome {
    sim::AirSpan span;
    bool duplicate = false;
    engine::TraceRead read = engine::TraceRead::None;
    std::optional<std::size_t> accepted;  // index in the receiver trace, possibly a later adoption

    // Apply per air slice. Only a loss splits at the peer's deaf edges.
    MemberUse use(bool peer_deaf) const;
};

struct MemberOutcomes {
    std::vector<MemberOutcome> members;  // same order as SentData
    std::size_t refusals = 0;            // count even an unpaired or duplicate refusal
    std::size_t unpaired_reads = 0;      // of no sent member, or a member's second read on
    std::size_t unpaired_acceptances = 0;
    std::size_t wrong_rung_bursts = 0;  // unique chirp, known but different read rung
};

MemberOutcomes memberOutcomes(const AuditCall& call, const SentData& data, SampleTime delay);

}  // namespace ultra::sweep

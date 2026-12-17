#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include "transfer_sweep/sent_data.hpp"

namespace ultra::sweep {

struct AckClaim {
    std::size_t record;  // AckSent in the receiver trace
    SampleTime begin;    // on the receiver clock
    bool valid;
};

struct AckChecks {
    std::vector<AckClaim> claims;
    std::optional<double> false_ack_s;  // first false claim or unmatched use, on the air
};

// Check every word that left the receiver, including those missed by the sender. Every
// word the sender applied must also have a unique origin in that turn.
AckChecks checkAcks(const AuditCall& call, const SentData& data);

}  // namespace ultra::sweep

#pragma once

#include <cstddef>
#include <iosfwd>

#include "transfer_sweep/audit.hpp"

namespace ultra::sweep {

// Emit the already measured rows. Sender 0 is A, sender 1 is B.
// The caller checks stream close too, before accepting the report.
bool writeTimeline(std::ostream& out, const AuditCall& call, const AuditEvidence& evidence,
                   std::size_t sender);

}  // namespace ultra::sweep

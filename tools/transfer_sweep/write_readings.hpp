#pragma once

#include <iosfwd>
#include <span>
#include <string_view>

#include "engine/call_trace.hpp"

namespace ultra::sweep {

// What the OFDM members of a call read and whether they decoded alone (docs/design/tools.md):
// one row a member of a burst whose descriptor was read, its equivalent SNR in dB at every rung.
// `call`: the row's first cells, a comma behind each.
void writeReadingColumns(std::ostream& out);
bool writeReadings(std::ostream& out, std::string_view call,
                   std::span<const engine::CallTrace> receiver);

}  // namespace ultra::sweep

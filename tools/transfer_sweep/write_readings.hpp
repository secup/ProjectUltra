#pragma once

#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <span>
#include <string>
#include <string_view>

#include "base/band.hpp"
#include "engine/call_trace.hpp"

namespace ultra::sweep {

// What the OFDM members of a call read and whether they decoded alone (docs/design/tools.md):
// one row a member of a burst whose descriptor was read, its equivalent SNR in dB at every rung.
// `call`: the row's first cells, a comma behind each. `band`: the call's.
void writeReadingColumns(std::ostream& out);
bool writeReadings(std::ostream& out, std::string_view call, Band band,
                   std::span<const engine::CallTrace> receiver);

// A sweep's rows for the call of `seed` in `cell`. Throws where they cannot be written.
std::string readingRows(std::size_t cell, std::uint64_t seed, Band band,
                        std::span<const engine::CallTrace> receiver);

}  // namespace ultra::sweep

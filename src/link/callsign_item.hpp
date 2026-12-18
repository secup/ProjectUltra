#pragma once

// A short call's first stream item (docs/design/link.md, The stream) carries the caller's
// packed callsign in a raw item with its own header.

#include <cstddef>

#include "link/file_stream.hpp"
#include "wire/station.hpp"

namespace ultra::link {

inline constexpr std::size_t kCallsignItemBytes = kFileHeaderBytes + wire::kCallsignBytes;

}  // namespace ultra::link

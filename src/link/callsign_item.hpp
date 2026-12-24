#pragma once

// A short call's first stream item (docs/design/link.md, The stream) carries the caller's
// packed callsign in a raw item with its own header.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "link/item_header.hpp"
#include "wire/data_frame.hpp"
#include "wire/station.hpp"

namespace ultra::link {

inline constexpr std::size_t kCallsignItemBytes = kFileHeaderBytes + wire::kCallsignBytes;
// Whether a stream still fits behind the caller's callsign item, as a short call sends it.
constexpr bool fitsBehindCallsign(std::size_t stream_bytes) {
    return stream_bytes <= wire::kStreamLimit - kCallsignItemBytes;
}

using CallsignItem = std::array<std::uint8_t, kCallsignItemBytes>;

CallsignItem encodeCallsignItem(const wire::Callsign& caller);

// Even a partial header must agree with an uncompressed, unchunked kind 1 of length 10.
bool matchesCallsignHead(std::span<const std::uint8_t> bytes);

// The complete record must also pass its CRC, canonical packing and this call's sender hash.
std::optional<wire::Callsign> decodeCallsignItem(
    std::span<const std::uint8_t, kCallsignItemBytes> bytes, wire::StationHash peer);

}  // namespace ultra::link

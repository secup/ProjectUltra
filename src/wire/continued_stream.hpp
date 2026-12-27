#pragma once

// A call that goes on with a stream an earlier call broke off (docs/design/link.md, Resume): what
// its Connect and ConnectAck say of it (wire.md, Layouts).

#include <cstdint>
#include <optional>

namespace ultra::wire {

// The furthest offset the fields' 24 bits name.
inline constexpr std::uint32_t kMaxContinuedOffset = 0xFFFFFF;

// The caller's: this call's content is the earlier stream's from byte `start` on, of which the
// callee acknowledged [0, held), whose CRC-32C is `crc`. start < held.
struct ContinuedStream {
    std::uint32_t start;
    std::uint32_t held;
    std::uint32_t crc;
    friend bool operator==(const ContinuedStream&, const ContinuedStream&) = default;
};

}  // namespace ultra::wire

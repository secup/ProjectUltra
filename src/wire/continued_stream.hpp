#pragma once

// A call that goes on with a stream an earlier call broke off (docs/design/link.md, Resume): what
// its Connect and ConnectAck say of it (wire.md, Layouts).

#include <cstdint>

namespace ultra::wire {

// The furthest offset the fields' 24 bits name.
inline constexpr std::uint32_t kMaxContinuedOffset = 0xFFFFFF;

// The caller's: this call's content is the earlier stream's from byte `start` on, of which the
// callee acknowledged [0, held), whose CRC-32C is `crc`. start < held; all zero: the call goes on
// with none.
struct ContinuedStream {
    std::uint32_t start = 0;
    std::uint32_t held = 0;
    std::uint32_t crc = 0;
    explicit operator bool() const { return held != 0; }
    friend bool operator==(const ContinuedStream&, const ContinuedStream&) = default;
};

}  // namespace ultra::wire

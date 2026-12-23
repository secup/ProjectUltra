#pragma once

// A data frame's content: a 6-byte header, then the payload. A frame whose payload is shorter than
// its capacity is marked partial and its payload ends with one 0x80 byte and zeros (ISO/IEC 7816-4
// padding), so no frame spends bytes on a length. Its block is sealed with its call's dataKey
// (wire/info_block.hpp's seal and acceptance), so a frame of an earlier call between the same
// stations fails like noise.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace ultra::wire {

inline constexpr std::size_t kDataHeaderBytes = 6;
// The stream offset's field is 24 bits (docs/design/wire.md, OFDM data frames and the descriptor):
// no frame's interval reaches past it, which bounds a transfer at 16 MiB.
inline constexpr std::uint32_t kStreamLimit = std::uint32_t{1} << 24;

// The header's distance from its epoch's first seq: 0 to 30 as it is, this for any further. Two
// full windows of the longest burst fit, so the frames that open an epoch all name its start.
inline constexpr std::uint8_t kFarFromOrigin = 31;

// Nothing in it depends on the frame's slot in its burst: a frame repeated in a later slot or
// burst is bit-identical, so its copies soft-combine (docs/design/link.md, W slots).
struct DataHeader {
    std::uint16_t seq;
    std::uint32_t offset;      // the payload's first byte in the stream, < kStreamLimit
    std::uint8_t from_origin;  // seq less its epoch's first seq, or kFarFromOrigin
    std::uint8_t move_epoch;   // 0..3
};

// The distance field of frame `seq` in an epoch whose first seq is `origin` (across the wrap).
constexpr std::uint8_t fromOrigin(std::uint16_t seq, std::uint16_t origin) {
    const auto distance = static_cast<std::uint16_t>(seq - origin);
    return distance < kFarFromOrigin ? static_cast<std::uint8_t>(distance) : kFarFromOrigin;
}

// The key that seals a call's data frames: callKey(pairKey(the frame's sender, its receiver), the
// call's seq, "DK").
std::uint32_t dataKey(std::uint32_t pair_key, std::uint16_t call_seq);

// The payload bytes a data frame of `content_bytes` holds.
constexpr std::size_t dataCapacityBytes(std::size_t content_bytes) {
    return content_bytes - kDataHeaderBytes;
}

// Writes header and payload into `content`, padding a short payload
// (payload.size() <= dataCapacityBytes(content.size()), offset + payload.size() <= kStreamLimit).
void packData(const DataHeader& header, std::span<const std::uint8_t> payload,
              std::span<std::uint8_t> content);

struct DataFrame {
    DataHeader header;
    std::span<const std::uint8_t> payload;  // a view into the parsed content
};

// A frame from decoded content; empty when a field is out of range, a partial frame's padding is
// malformed, or its interval passes kStreamLimit.
std::optional<DataFrame> parseData(std::span<const std::uint8_t> content);

}  // namespace ultra::wire

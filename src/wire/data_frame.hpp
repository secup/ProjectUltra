#pragma once

// A data frame's content: a 4-byte header, then the payload. A frame whose payload is shorter than
// its capacity is marked partial and its payload ends with one 0x80 byte and zeros (ISO/IEC 7816-4
// padding), so no frame spends bytes on a length.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace ultra::wire {

inline constexpr std::size_t kDataHeaderBytes = 4;

struct DataHeader {
    std::uint16_t seq;
    std::uint8_t index;       // 0..15, its position in its burst
    std::uint8_t count;       // 1..16, the burst's frames
    bool last_of_turn;        // the sender goes to receive after this burst
    bool epoch_rebase;        // the sender restarted its sequence window
    std::uint8_t move_epoch;  // 0..3
};

// The payload bytes a data frame of `content_bytes` holds.
constexpr std::size_t dataCapacityBytes(std::size_t content_bytes) {
    return content_bytes - kDataHeaderBytes;
}

// Writes header and payload into `content`, padding a short payload
// (payload.size() <= dataCapacityBytes(content.size())).
void packData(const DataHeader& header, std::span<const std::uint8_t> payload,
              std::span<std::uint8_t> content);

struct DataFrame {
    DataHeader header;
    std::span<const std::uint8_t> payload;  // a view into the parsed content
};

// A frame from decoded content; empty when a field is out of range or a partial frame's padding
// is malformed.
std::optional<DataFrame> parseData(std::span<const std::uint8_t> content);

}  // namespace ultra::wire

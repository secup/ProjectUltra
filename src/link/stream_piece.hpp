#pragma once

// One contiguous interval of a transfer's stream (docs/design/wire.md, OFDM data frames and the
// descriptor): its first byte's offset in the stream and its bytes. A data frame carries one; the
// receiver places it by its offset, never by its seq.

#include <cstdint>
#include <vector>

namespace ultra::link {

struct StreamPiece {
    std::uint32_t offset = 0;
    std::vector<std::uint8_t> bytes;

    bool operator==(const StreamPiece&) const = default;
};

}  // namespace ultra::link

#pragma once

// One contiguous interval of a transfer's stream (docs/design/wire.md, OFDM data frames and the
// descriptor): its first byte's offset in the stream and its bytes. A data frame carries one; the
// receiver places it by its offset, never by its seq.

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace ultra::link {

struct StreamPiece {
    std::uint32_t offset = 0;
    std::vector<std::uint8_t> bytes;

    bool operator==(const StreamPiece&) const = default;
};

// Where a piece lies in the stream, without its bytes.
struct StreamInterval {
    std::uint32_t offset;
    std::uint32_t length;
};

// The stream bytes `bytes`, starting at `offset`, cut into pieces of `capacity` bytes (> 0); only
// the last may be short. The first cut can include a short call's prefix without copying the
// whole file. On a re-cut the runs already include those bytes at their stream offsets.
inline std::vector<StreamPiece> cutRun(std::uint32_t offset, std::span<const std::uint8_t> bytes,
                                       std::size_t capacity,
                                       std::span<const std::uint8_t> prefix = {}) {
    assert(capacity > 0);
    std::vector<StreamPiece> pieces;
    pieces.reserve((prefix.size() + bytes.size() + capacity - 1) / capacity);
    while (!prefix.empty() || !bytes.empty()) {
        const auto head = prefix.first(std::min(capacity, prefix.size()));
        const auto body = bytes.first(std::min(capacity - head.size(), bytes.size()));
        StreamPiece piece{.offset = offset, .bytes = {}};
        piece.bytes.resize(head.size() + body.size());
        auto next = std::ranges::copy(head, piece.bytes.begin()).out;
        std::ranges::copy(body, next);
        pieces.push_back(std::move(piece));
        offset += static_cast<std::uint32_t>(head.size() + body.size());
        prefix = prefix.subspan(head.size());
        bytes = bytes.subspan(body.size());
    }
    return pieces;
}

}  // namespace ultra::link

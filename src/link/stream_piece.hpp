#pragma once

// One contiguous interval of a transfer's stream (docs/design/wire.md, OFDM data frames and the
// descriptor): its first byte's offset in the stream and its bytes. A data frame carries one; the
// receiver places it by its offset, never by its seq.

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace ultra::link {

struct StreamPiece {
    std::uint32_t offset = 0;
    std::vector<std::uint8_t> bytes;

    bool operator==(const StreamPiece&) const = default;
};

// The stream bytes `bytes`, starting at `offset`, cut into pieces of `capacity` bytes (> 0); only
// the last may be short. A file's first cut and an ARQ re-cut are this one cut.
inline std::vector<StreamPiece> cutRun(std::uint32_t offset, std::span<const std::uint8_t> bytes,
                                       std::size_t capacity) {
    assert(capacity > 0);
    std::vector<StreamPiece> pieces;
    pieces.reserve((bytes.size() + capacity - 1) / capacity);
    for (std::size_t at = 0; at < bytes.size(); at += capacity) {
        const std::span<const std::uint8_t> piece =
            bytes.subspan(at, std::min(capacity, bytes.size() - at));
        pieces.push_back({.offset = static_cast<std::uint32_t>(offset + at),
                          .bytes = std::vector<std::uint8_t>(piece.begin(), piece.end())});
    }
    return pieces;
}

}  // namespace ultra::link

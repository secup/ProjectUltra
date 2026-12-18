#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/splitmix64.hpp"
#include "link/file_stream.hpp"
#include "link/stream_piece.hpp"

namespace link_fixture {

// ARQ cases count the original frames. Deterministic noise keeps the file raw even
// when a test spans several repetitions of a byte counter.
inline std::vector<std::uint8_t> noiseFile(std::size_t size) {
    std::uint64_t seed = 5;
    std::vector<std::uint8_t> file(size);
    for (std::uint8_t& byte : file)
        byte = static_cast<std::uint8_t>(ultra::splitmix64Next(seed) >> 56);
    return file;
}

inline std::vector<ultra::link::StreamPiece> piecesOf(std::span<const std::uint8_t> file,
                                                      std::size_t capacity) {
    const auto encoded = ultra::link::encodeFile(file);
    return ultra::link::cutRun(0, encoded.value().bytes, capacity);
}

}  // namespace link_fixture

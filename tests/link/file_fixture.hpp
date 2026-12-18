#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "base/splitmix64.hpp"
#include "check.hpp"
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

// These fixtures provide encodable files. Record a failed preparation at its source.
inline ultra::link::FileStream encodedFile(std::span<const std::uint8_t> file) {
    auto encoded = ultra::link::encodeFile(file);
    CHECK(encoded.has_value());
    if (!encoded) return {};
    return std::move(*encoded);
}

inline std::vector<ultra::link::StreamPiece> piecesOf(std::span<const std::uint8_t> file,
                                                      std::size_t capacity) {
    return ultra::link::cutRun(0, encodedFile(file).bytes, capacity);
}

}  // namespace link_fixture

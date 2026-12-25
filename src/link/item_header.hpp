#pragma once

// The common eight bytes of every stream item (docs/design/link.md, The stream).
#include <cstddef>
#include <cstdint>
#include <span>

#include "wire/info_block.hpp"

namespace ultra::link {

inline constexpr std::size_t kFileHeaderBytes = 8;

namespace item {

inline constexpr int kByteBits = 8;
inline constexpr std::uint32_t kMetadataKind = std::uint32_t{2} << 24;

// Into four bytes already in place: no push_back after a reserve, which GCC 14 at -O2 reports as
// a free of a non-heap object (-Wfree-nonheap-object, a false positive on vector's growth path).
inline void putBigEndian(std::uint32_t value, std::span<std::uint8_t> out) {
    for (std::size_t i = 0; i < 4; ++i)
        out[i] = static_cast<std::uint8_t>(value >> ((3 - i) * kByteBits));
}

inline std::uint32_t readBigEndian(std::span<const std::uint8_t> bytes) {
    std::uint32_t value = 0;
    for (std::size_t i = 0; i < 4; ++i)
        value = (value << kByteBits) | bytes[i];
    return value;
}

inline void seal(std::span<std::uint8_t> header, std::uint32_t flags,
                 std::span<const std::uint8_t> content) {
    putBigEndian(flags | static_cast<std::uint32_t>(content.size()), header.first(4));
    putBigEndian(wire::crc32c(content), header.subspan(4, 4));
}

// The content's checksum, as its header gives it.
inline std::uint32_t sealedCrc(std::span<const std::uint8_t> header) {
    return readBigEndian(header.subspan(4, 4));
}

inline bool crcMatches(std::span<const std::uint8_t> header,
                       std::span<const std::uint8_t> content) {
    return wire::crc32c(content) == sealedCrc(header);
}

}  // namespace item
}  // namespace ultra::link

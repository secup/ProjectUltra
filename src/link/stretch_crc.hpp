#pragma once

// The CRC-32C of any stretch of bytes that only grow at their end, at a cost that does not grow
// with the stretch: many stretches of the same bytes cost no more than reading them once.

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace ultra::link {

class StretchCrc {
   public:
    // A checksum is kept every so many bytes. They take a sixteenth of the bytes' room, and at each
    // end of a stretch at most 63 bytes are read again.
    static constexpr std::size_t kSpacing = 64;

    // Of `bytes`' [from, to): the bytes of the calls before, and what was added since. Adds the
    // bytes it read to `read`.
    std::uint32_t of(std::span<const std::uint8_t> bytes, std::size_t from, std::size_t to,
                     std::uint64_t& read);

   private:
    std::uint32_t upTo(std::span<const std::uint8_t> bytes, std::size_t end,
                       std::uint64_t& read) const;

    std::vector<std::uint32_t> kept_{0};  // of the first 0, 1, 2, ... times kSpacing bytes
};

}  // namespace ultra::link
